//! The other half of the core: **device mode**, where the guest is the
//! peripheral and somebody else is the host.
//!
//! # What changes, and what does not
//!
//! Nothing about the block's shape. The same `GRSTCTL`, the same shared receive
//! FIFO, the same `GRXSTSP` announcing packets one at a time, the same
//! `GINTSTS` collapsing to one pin. What changes is the *direction of the
//! arrows*: host channels become **endpoints**, and instead of the core putting
//! a token on the wire because a channel was armed, the core answers a token
//! somebody else put there.
//!
//! ```text
//!   host (elsewhere)          this core, in device mode           guest
//!   ────────────────          ─────────────────────────           ─────
//!   SETUP  ─────────────────► RX FIFO: SETUP data + complete ──► GRXSTSP, DFIFO
//!                             DOEPINT0.STUP ──► DAINT ──► GINTSTS.OEPINT ──► irq
//!   IN     ─────────────────► DIEPCTLn.EPENA?  the staged packet ◄── DFIFO(n)
//!          ◄──── the reply    DIEPINTn.XFRC ──► DAINT ──► GINTSTS.IEPINT
//!   OUT    ─────────────────► DOEPCTLn.EPENA?  RX FIFO ──────────► GRXSTSP, DFIFO
//! ```
//!
//! # It is a [`UsbDevice`], not a [`Peripheral`](crate::bus::usb::Peripheral)
//!
//! That is the whole seam question, and it is worth stating plainly because the
//! tempting answer is wrong. [`crate::bus::usb::Peripheral`] is
//! [`crate::bus::usb::Endpoint0`] wrapped around a
//! [`crate::bus::usb::Function`]: it answers the eleven standard requests of
//! USB 2.0 §9.4 **in the emulator**, out of a descriptor table the emulator
//! holds. That is exactly what must *not* happen here. In device mode the
//! guest's firmware owns `GET_DESCRIPTOR`, owns `SET_ADDRESS`, owns the
//! descriptors, and gets them wrong in its own way if it is buggy — which is
//! the entire point of emulating it.
//!
//! So [`Dwc2Gadget`] implements [`UsbDevice`] directly. The trait's own
//! documentation anticipated this: *"implemented by `Peripheral` for anything
//! built the ordinary way, and directly by anything that genuinely is not,
//! which so far is nothing."* This is the something.
//!
//! # NAK is the whole synchronisation story
//!
//! A transaction arrives synchronously — a host controller, or a host-side
//! driver, calls straight into [`UsbDevice::transfer_in`] — and the guest is
//! not running at that instant. It cannot be: it is the same machine, or
//! another one, and either way it makes progress between transactions and not
//! during them.
//!
//! Nothing needs to be invented for that, because USB already has the answer. A
//! device that has not queued its reply yet answers `NAK`, and the host comes
//! back next frame. So the rule here is that **an endpoint that is not armed
//! NAKs**, and a firmware that has armed `DIEPCTLn.EPENA` and pushed its bytes
//! into the FIFO is one whose next `IN` gets them. No queue, no callback, no
//! deferred completion.
//!
//! # Soft connect is what puts the device on the bus
//!
//! On the L4, H7, U5 and BCM2835 variants `DCTL.SDIS` resets **set** — the
//! core comes up soft-disconnected; RM0351 gives `DCTL` the reset value
//! `0x0000_0002` for that reason. So a board with one of those cores does not
//! have a device on the bus until its firmware clears that bit, which is
//! exactly what a real board does with the pull-up on D+. Clearing it is what
//! calls [`UsbBus::attach`](crate::bus::usb::UsbBus::attach); setting it again,
//! or selecting host mode, is what calls `detach`.
//!
//! The F2/F4 core is the exception: RM0033 and RM0090 give `DCTL` the reset
//! value `0x0000_0000`, and a `GRSTCTL.CSRST` "clears ... all the CSR register
//! bits" bar a list `DCTL` is not on. So [`Variant::F4`] is soft-connected
//! out of reset and after a core soft reset, and attaches as soon as
//! `GUSBCFG.FDMOD` puts it in device mode; `SDIS` is set only by firmware.
//! Firmware written for that silicon need not touch `SDIS` at all.
//!
//! # Buffer DMA: the H7's and the ESP32-S3's device half
//!
//! [`Variant::H7`] and [`Variant::Esp32s3`] synthesise the core with its
//! internal DMA, and with `GAHBCFG.DMAEN` set their device half stops using the
//! FIFO windows. Every endpoint gets a fourth register, `DIEPDMAn` at `0x914 +
//! 0x20 * n` and `DOEPDMAn` at `0xB14 + 0x20 * n`, holding where in memory its
//! data comes from or goes to, and the core masters the bus — the `space =` a
//! board gives it ([`super::dma`]'s port, shared with the BCM2835's host
//! channels) — to move it:
//!
//! ```text
//!   host (elsewhere)          this core, DMAEN set                guest memory
//!   ────────────────          ────────────────────                ────────────
//!   SETUP  ─────────────────► RX FIFO ── DOEPCTL0.EPENA? ──────► DOEPDMA0 += 8
//!                             DOEPINT0.STUP, EPENA cleared
//!   IN     ─────────────────► DIEPCTLn.EPENA?  the packet ◄───── DIEPDMAn += len
//!          ◄──── the reply    DIEPINTn.XFRC once PKTCNT is zero
//!   OUT    ─────────────────► DOEPCTLn.EPENA?  RX FIFO ────────► DOEPDMAn += len
//!                             DOEPINTn.XFRC once PKTCNT is zero or a packet is short
//! ```
//!
//! * **`IN` data comes from `DIEPDMAn`**, a packet at a time, and the register
//!   advances by what was sent. RM0433 §57.14.58: "This field holds the start
//!   address in the external memory from which the data for the endpoint must
//!   be fetched. This register is incremented on every AHB transaction." The
//!   transmit FIFO is the bus master's here, so it always reads empty.
//! * **`OUT` and `SETUP` data go to `DOEPDMAn`**, which advances the same way.
//!   The S3 TRM §32.3.5.2: "When the endpoint or channel is enabled, the
//!   internal DMA will pop the data payload from RX FIFO into the buffer".
//!   The receive FIFO still exists — a packet still lands there first — but
//!   it is the bus master's: `GRXSTSP` announces nothing to the application
//!   and `GINTSTS.RXFLVL` stays clear. `DOEPINTn.XFRC` and `STUP` rise as the
//!   bus master retires the "transfer completed" and "setup stage done"
//!   entries, where in slave mode the application's `GRXSTSP` pop raises them.
//! * **A `SETUP` waits for its endpoint.** RM0433 §57.15.6 (*SETUP
//!   transactions*): "In DMA mode, the OUT endpoint must also be enabled, to
//!   transfer the received SETUP packet data from the internal receive FIFO to
//!   the external memory", and "If the application does not enable EP0 before
//!   the host sends the SETUP packet, the controller acknowledges (ACKs) the
//!   SETUP packet and stores it in the FIFO. However, it does not write to the
//!   memory until EP0 is enabled". So a `SETUP` is acknowledged as in slave
//!   mode, and written out when `DOEPCTLn.EPENA` is next set; then, per the
//!   same section, "The core clears the endpoint enable bit for control OUT
//!   endpoints". While anything is waiting in the receive FIFO an `OUT` data
//!   packet is `NAK`ed rather than queued behind it — a full FIFO's answer, and
//!   what makes the data stage of a control write wait for the firmware to
//!   have seen its `SETUP`.
//! * **A failed bus-master access raises `AHBERR`** (bit 2 of `DIEPINTn` and
//!   `DOEPINTn`, RM0433 §57.14.56 and §57.14.62: "generated only in internal
//!   DMA mode when there is an AHB error during an AHB read/write"). An `IN`
//!   whose data cannot be fetched is `NAK`ed and its endpoint disabled; an
//!   `OUT` packet that cannot be stored is lost. A board with no `space =`
//!   gets exactly this.
//!
//! What stays as in slave mode: the registers, the transfer-size and
//! packet-count bookkeeping, the interrupt tree, the address latching, and
//! every `NAK`/`STALL` rule. `DMAEN` clear is slave mode, unchanged. The
//! addresses advance by the bytes moved, and an `OUT` packet writes exactly
//! its bytes — the host channels' rule ([`super::dma`]); what a 32-bit AHB
//! master does with the tail of a short packet's last word is not something
//! the manuals say, and a buffer sized for whole packets never sees it.
//! **Back-to-back `SETUP` rewinding** (`B2BSTUP`, "the controller rewinds the
//! DMA address for the endpoint … and overwrites the first SETUP packet") is
//! not modelled: a fourth `SETUP` lands after the third.
//!
//! # Things that take effect later
//!
//! Four requests are answered by the core *after* the store that makes them,
//! never inside it, and a firmware written for silicon depends on that:
//!
//! * **`DCTL.SGINAK` / `SGONAK`.** `GINTSTS.GINAKEFF` / `GONAKEFF` (and
//!   `DCTL.GINSTS` / `GONSTS`, which read the same state) rise once the NAK
//!   "has taken effect in the core" — eight PHY clocks
//!   later here. `CGINAK` / `CGONAK` clear them, and a set still on its way,
//!   at once.
//! * **`DIEPCTLn.SNAK`** sets `NAKSTS` at once and raises `DIEPINTn.INEPNE`
//!   ("IN endpoint NAK effective") the same interval later; `CNAK` clears
//!   both, and cancels one on its way.
//! * **`DIEPCTLn.EPDIS`** — *Disabling an IN endpoint* in the device
//!   programming model RM0090, RM0432 and RM0433 share: `SNAK`, wait for
//!   `INEPNE`, then `EPDIS` and `SNAK`, then wait for `EPDISD`. The core
//!   clears `EPDIS` and `EPENA` and sets `DIEPINTn.EPDISD` the interval after
//!   the `EPDIS` store, or after a pending `INEPNE`, whichever is later.
//! * **`DOEPCTLn.EPDIS`** — *Disabling an OUT endpoint*: `SGONAK`, wait for
//!   `GONAKEFF`, then `EPDIS` and `SNAK`, then wait for `EPDISD`, which
//!   "indicates that the OUT endpoint is completely disabled". The disable
//!   completes only **under global OUT NAK**: the interval after the store if
//!   `GONAKEFF` is already set, the interval after it rises otherwise — and
//!   never, while it does not. Until then `EPDIS` and `EPENA` read back set.
//!   "The core clears this bit before setting the Endpoint disabled
//!   interrupt" (`DOEPCTLx.EPDIS`), which is the order here.
//!
//! `EPDIS` written while `EPENA` is clear is dropped: "The application must
//! set this bit only if Endpoint enable is already set for this endpoint",
//! and there is nothing to disable. A disable still pending is **dropped
//! without an `EPDISD`** when something else takes the endpoint off the bus
//! first: a store that clears `USBAEP` (*Deactivating an endpoint*, after
//! which "the core ignores tokens addressed to that endpoint"), a USB reset,
//! or `DCTL.SDIS`. The manuals do not say what silicon does there, and an
//! endpoint that answers nothing has nothing left to disable; what they do
//! make plain is that the interrupt does not come out of the store — a
//! firmware that sets `SNAK` and `EPDIS` and then masks the endpoint (rsemu
//! #190) masks it before anything is raised.
//!
//! Every delay is a scheduled event of this lazily advanced device
//! ([`super::Dwc2::next_event_tick`]), counted in PHY clocks of
//! [`super::Params::phy_ticks`] domain ticks, so a guest that polls for the
//! bit sees it rise at a deterministic tick and a guest that sleeps is woken
//! by the interrupt.
//!
//! # What is deliberately not here
//!
//! * **Dedicated `SETUP` back-to-back handling.** `DOEPTSIZ0.STUPCNT` stores,
//!   reads back and is decremented, and `DOEPINT.B2BSTUP` is defined and never
//!   raised: this model delivers one setup packet per transaction and there is
//!   nothing that can arrive behind it.
//! * **The global `OUT` NAK's receive-FIFO entry.** `SGONAK` takes effect
//!   after eight PHY clocks (see *Things that take effect later*
//!   below), and the global NAK state **is** honoured: with it set, every
//!   endpoint NAKs. What is not modelled is the `PKTSTS = 0001b` "global OUT
//!   NAK" entry the core pushes into the receive FIFO, because nothing here
//!   can be mid-packet when the bit is set.
//! * **Remote wakeup and suspend.** `DCTL.RWUSIG` stores and reads back;
//!   `DSTS.SUSPSTS` reads zero. There is no idle bus in this fabric to be
//!   suspended from — a modelled host that stops issuing transactions is
//!   indistinguishable from one that is busy — so inventing a suspend timer
//!   would be inventing an event.
//! * **Isochronous frame parity and the data toggle.** `DIEPCTLn.SD0PID` and
//!   `SODDFRM` are accepted and dropped: they are self-clearing selectors, and
//!   this fabric carries no PID on an endpoint transaction for them to select.
//!   Same reason `HCCHAR.ODDFRM` is inert on the host side.
//!
//! # Sources
//!
//! Buffer DMA is from ST's **RM0433** Rev 9 §57 (the STM32H7's OTG_HS:
//! §57.14.58 and §57.14.64 for `DIEPDMAx`/`DOEPDMAx`, §57.15.4 *DMA mode*,
//! §57.15.6's SETUP-transaction sequence), the **ESP32-S3 Technical Reference
//! Manual** v1.8 §32.3.5 (*DMA Modes and Slave Mode*), and ESP-IDF's
//! `soc/esp32s3/register/soc/usb_reg.h` (Apache-2.0) for the S3's register
//! offsets and bit positions.
//!
//! ST's **RM0090** §34.15.3 (the device-mode register map: `DCFG`, `DCTL`,
//! `DSTS`, `DIEPMSK`/`DOEPMSK`, `DAINT`, `DIEPCTLn`/`DOEPCTLn`,
//! `DIEPINTn`/`DOEPINTn`, `DIEPTSIZn`/`DOEPTSIZn`, `DTXFSTSn`, `DIEPTXFn`) and
//! §34.15.2 for `GRXSTSP`'s device-mode `PKTSTS` encoding, together with the
//! **USB 2.0 specification** §8.4 for what a transaction is, §8.5.3 for the
//! three stages of a control transfer and §9.2.7 for the rule that a `SETUP` is
//! never `NAK`ed or `STALL`ed. **No driver and no emulator was consulted**: the
//! Linux dwc2 gadget driver is GPLv2 and ST's device library is
//! vendor-licensed, and neither was opened (`ROADMAP.md` §1).

#[cfg(test)]
mod tests;

use alloc::collections::VecDeque;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::usb::{Completion, DeviceAddress, SetupPacket, Speed, Status, UsbDevice};
use crate::core::error::{Error, Result};
use crate::core::state::{Sink, Source};
use alloc::sync::Weak;

use super::{
    DPID_DATA0, Dwc2, GAHBCFG, PKTSTS_IN_COMPLETE, PKTSTS_IN_DATA, RXSTS_BCNT_SHIFT,
    RXSTS_DPID_SHIFT, RXSTS_PKTSTS_SHIFT, RxPacket, State, Variant, words_of,
};

// ---------------------------------------------------------------------------
// Register offsets (RM0090 §34.15.3)
// ---------------------------------------------------------------------------

/// Device configuration.
pub(super) const DCFG: u64 = 0x800;
/// Device control.
pub(super) const DCTL: u64 = 0x804;
/// Device status. Read-only.
pub(super) const DSTS: u64 = 0x808;
/// `IN` endpoint common interrupt mask.
pub(super) const DIEPMSK: u64 = 0x810;
/// `OUT` endpoint common interrupt mask.
pub(super) const DOEPMSK: u64 = 0x814;
/// All-endpoints interrupt. Read-only.
pub(super) const DAINT: u64 = 0x818;
/// All-endpoints interrupt mask.
pub(super) const DAINTMSK: u64 = 0x81c;
/// V\_BUS discharge time.
pub(super) const DVBUSDIS: u64 = 0x828;
/// V\_BUS pulsing time.
pub(super) const DVBUSPULSE: u64 = 0x82c;
/// Which endpoints' `TXFE` reaches `DAINT`.
pub(super) const DIEPEMPMSK: u64 = 0x834;

/// Where the `IN` endpoint register triples start.
pub(super) const DIEP_BASE: u64 = 0x900;
/// Where the `OUT` endpoint register triples start.
pub(super) const DOEP_BASE: u64 = 0xb00;
/// The stride between one endpoint's registers and the next.
pub(super) const EP_STRIDE: u64 = 0x20;

/// `DIEPTXF1`. Endpoint *n*'s transmit FIFO sizing is at `DIEPTXF_BASE +
/// (n - 1) * 4`; endpoint zero's is `GNPTXFSIZ`, which is why this starts at
/// one rather than zero.
pub(super) const DIEPTXF_BASE: u64 = 0x104;

// -- DCFG -------------------------------------------------------------------

/// Device speed, bits 1:0.
const DCFG_DSPD_MASK: u32 = 0x3;
/// `DSPD`: high speed.
const DSPD_HIGH: u32 = 0;
/// `DSPD`: full speed on a high-speed (ULPI) transceiver.
const DSPD_FULL_HS_PHY: u32 = 1;
/// `DSPD`: low speed.
const DSPD_LOW: u32 = 2;
/// `DSPD`: full speed on the internal full-speed transceiver — what an OTG_FS
/// is, and what its firmware writes.
const DSPD_FULL_FS_PHY: u32 = 3;
/// The device address `SET_ADDRESS` gave us, bits 10:4.
const DCFG_DAD_SHIFT: u32 = 4;
/// The width of that field.
const DCFG_DAD_MASK: u32 = 0x7f;
/// What software may set: the speed, the non-zero-length-status handshake bit,
/// the address and the periodic frame interval.
const DCFG_WRITABLE: u32 =
    DCFG_DSPD_MASK | (1 << 2) | (DCFG_DAD_MASK << DCFG_DAD_SHIFT) | (0x3 << 11);

// -- DCTL -------------------------------------------------------------------

/// Remote wakeup signalling.
const DCTL_RWUSIG: u32 = 1 << 0;
/// **Soft disconnect.** Set out of reset on the L4, H7, U5 and BCM2835
/// variants, where the core comes up off the bus; clear on the F2/F4.
pub(super) const DCTL_SDIS: u32 = 1 << 1;
/// Global `IN` NAK is in effect. Read-only; `SGINAK`/`CGINAK` drive it.
const DCTL_GINSTS: u32 = 1 << 2;
/// Global `OUT` NAK is in effect. Read-only; `SGONAK`/`CGONAK` drive it.
const DCTL_GONSTS: u32 = 1 << 3;
/// Set global `IN` NAK. Self-clearing.
const DCTL_SGINAK: u32 = 1 << 7;
/// Clear global `IN` NAK. Self-clearing.
const DCTL_CGINAK: u32 = 1 << 8;
/// Set global `OUT` NAK. Self-clearing.
const DCTL_SGONAK: u32 = 1 << 9;
/// Clear global `OUT` NAK. Self-clearing.
const DCTL_CGONAK: u32 = 1 << 10;
/// The bits software may set directly: wakeup signalling, soft disconnect, the
/// test control field and "power-on programming done".
const DCTL_WRITABLE: u32 = DCTL_RWUSIG | DCTL_SDIS | (0x7 << 4) | (1 << 11);
/// `DCTL` out of reset on [`Variant::F4`]: RM0033 Rev 10 (OTG_FS_DCTL, p.
/// 1001) and RM0090 Rev 23 (OTG_FS_DCTL and OTG_HS_DCTL) both give "Reset
/// value: 0x0000 0000", so the F2/F4 core is soft-*connected*.
const DCTL_RESET_VALUE_F4: u32 = 0;
/// `DCTL` out of reset on the later cores: RM0351 §47.15.29 (and RM0433,
/// RM0456) give "Reset value: 0x0000 0002", soft-disconnected.
const DCTL_RESET_VALUE_SDIS: u32 = DCTL_SDIS;

// -- DSTS -------------------------------------------------------------------

/// Suspend status. Always clear here — see the module docs.
const DSTS_SUSPSTS: u32 = 1 << 0;
/// Enumerated speed, bits 2:1.
const DSTS_ENUMSPD_SHIFT: u32 = 1;
/// The frame number of the last `SOF`, bits 21:8.
const DSTS_FNSOF_SHIFT: u32 = 8;

// -- DIEPCTLn / DOEPCTLn ----------------------------------------------------

/// Maximum packet size, bits 10:0 — but only two bits on endpoint zero, where
/// it is an *encoding* rather than a number.
const EPCTL_MPSIZ_MASK: u32 = 0x7ff;
/// The endpoint is active in the current configuration.
const EPCTL_USBAEP: u32 = 1 << 15;
/// The endpoint is NAKing. Read-only; `SNAK`/`CNAK` drive it.
const EPCTL_NAKSTS: u32 = 1 << 17;
/// Endpoint type, bits 19:18 — the same encoding an endpoint descriptor carries
/// (USB 2.0 §9.6.6).
const EPCTL_EPTYP_SHIFT: u32 = 18;
/// Snoop mode, `OUT` endpoints only.
const EPCTL_SNPM: u32 = 1 << 20;
/// Stall this endpoint.
const EPCTL_STALL: u32 = 1 << 21;
/// Which transmit FIFO an `IN` endpoint uses, bits 25:22.
const EPCTL_TXFNUM_SHIFT: u32 = 22;
/// Clear the NAK. Self-clearing.
const EPCTL_CNAK: u32 = 1 << 26;
/// Set the NAK. Self-clearing.
const EPCTL_SNAK: u32 = 1 << 27;
/// Set `DATA0`, or select an even frame. Self-clearing.
const EPCTL_SD0PID: u32 = 1 << 28;
/// Select an odd frame. Self-clearing.
const EPCTL_SODDFRM: u32 = 1 << 29;

const _: () = {
    // A compile-time note that the two frame/toggle selectors really are
    // accepted and dropped rather than stored: they are not in the writable
    // set, and a later edit that put them there would be claiming this model
    // carries a data toggle on an endpoint transaction, which it does not.
    assert!(EPCTL_WRITABLE & (EPCTL_SD0PID | EPCTL_SODDFRM) == 0);
};
/// Disable the endpoint.
const EPCTL_EPDIS: u32 = 1 << 30;
/// Arm the endpoint: it will answer the next transaction.
const EPCTL_EPENA: u32 = 1 << 31;
/// The bits that are software's to hold. The self-clearing ones
/// (`CNAK`/`SNAK`/`SD0PID`/`SODDFRM`) are acted on and not stored, and
/// `NAKSTS`, `EPENA` and `EPDIS` are handled by hand.
const EPCTL_WRITABLE: u32 = EPCTL_MPSIZ_MASK
    | EPCTL_USBAEP
    | (0x3 << EPCTL_EPTYP_SHIFT)
    | EPCTL_SNPM
    | EPCTL_STALL
    | (0xf << EPCTL_TXFNUM_SHIFT);

// -- DIEPINTn ---------------------------------------------------------------

/// The transfer finished.
pub(super) const DIEPINT_XFRC: u32 = 1 << 0;
/// The endpoint was disabled by software.
const DIEPINT_EPDISD: u32 = 1 << 1;
/// The bus master's access failed. Buffer DMA only (RM0433 §57.14.56; bit 2
/// of ESP-IDF's `USB_DIEPINT0_REG`, `USB_D_AHBERR0`).
pub(super) const DIEPINT_AHBERR: u32 = 1 << 2;
/// A timeout on a control `IN`. Never raised: this fabric has no lost packets.
const DIEPINT_TOC: u32 = 1 << 3;
/// An `IN` token arrived when the transmit FIFO was empty.
pub(super) const DIEPINT_ITTXFE: u32 = 1 << 4;
/// The `IN` endpoint NAK became effective.
const DIEPINT_INEPNE: u32 = 1 << 6;
/// The transmit FIFO is empty. **Derived, not latched** — it is a level, and it
/// reaches `DAINT` through `DIEPEMPMSK` rather than `DIEPMSK`.
const DIEPINT_TXFE: u32 = 1 << 7;
/// Every bit `DIEPINTn` defines.
const DIEPINT_MASK: u32 = DIEPINT_XFRC
    | DIEPINT_EPDISD
    | DIEPINT_AHBERR
    | DIEPINT_TOC
    | DIEPINT_ITTXFE
    | DIEPINT_INEPNE
    | DIEPINT_TXFE;
/// The subset software clears by writing one. `TXFE` is not in it: it is
/// derived from whether the FIFO is empty, and a write cannot make it not be.
const DIEPINT_W1C: u32 = DIEPINT_MASK & !DIEPINT_TXFE;

// -- DOEPINTn ---------------------------------------------------------------

/// The transfer finished.
pub(super) const DOEPINT_XFRC: u32 = 1 << 0;
/// The endpoint was disabled by software.
const DOEPINT_EPDISD: u32 = 1 << 1;
/// The bus master's access failed. Buffer DMA only (RM0433 §57.14.62; bit 2
/// of ESP-IDF's `USB_DOEPINT0_REG`, `USB_AHBERR0`).
pub(super) const DOEPINT_AHBERR: u32 = 1 << 2;
/// A `SETUP` transaction completed. **The interrupt enumeration turns on.**
pub(super) const DOEPINT_STUP: u32 = 1 << 3;
/// An `OUT` token arrived while the endpoint was disabled.
const DOEPINT_OTEPDIS: u32 = 1 << 4;
/// Two `SETUP` packets back to back. Defined and never raised — see the module
/// docs.
const DOEPINT_B2BSTUP: u32 = 1 << 6;
/// Every bit `DOEPINTn` defines, all of them write-1-to-clear.
const DOEPINT_MASK: u32 = DOEPINT_XFRC
    | DOEPINT_EPDISD
    | DOEPINT_AHBERR
    | DOEPINT_STUP
    | DOEPINT_OTEPDIS
    | DOEPINT_B2BSTUP;

// -- DIEPTSIZn / DOEPTSIZn --------------------------------------------------

/// Transfer size, bits 18:0 — bits 6:0 on endpoint zero.
const DTSIZ_XFRSIZ_MASK: u32 = 0x7_ffff;
/// Endpoint zero's narrower transfer size.
const DTSIZ0_XFRSIZ_MASK: u32 = 0x7f;
/// Packet count, bits 28:19 — narrower on endpoint zero, and not the same
/// width in each direction there.
const DTSIZ_PKTCNT_SHIFT: u32 = 19;
/// The packet-count field's width.
const DTSIZ_PKTCNT_MASK: u32 = 0x3ff;
/// `DIEPTSIZ0.PKTCNT`, bits 20:19: an `IN` transfer on endpoint zero may be up
/// to three packets, so up to 127 bytes in one transfer. RM0351 Rev 11
/// §47.15.48 gives `PKTCNT[1:0]` beside the 7-bit `XFRSIZ`; RM0432, RM0090
/// and RM0433 lay `DIEPTSIZ0` out the same way.
const DIEPTSIZ0_PKTCNT_MASK: u32 = 0x3;
/// `DOEPTSIZ0.PKTCNT`, bit 19 alone (RM0351 §47.15.53, bits 28:20 reserved):
/// an `OUT` transfer on endpoint zero is one packet.
const DOEPTSIZ0_PKTCNT_MASK: u32 = 0x1;
/// `DOEPTSIZ0.STUPCNT`, bits 30:29: how many back-to-back setup packets the
/// endpoint will take.
const DTSIZ0_STUPCNT_SHIFT: u32 = 29;

// -- GINTSTS, the device-mode half ------------------------------------------

/// The global `IN` NAK became effective. Read-only.
const GINT_GINAKEFF: u32 = 1 << 6;
/// The global `OUT` NAK became effective. Read-only.
const GINT_GONAKEFF: u32 = 1 << 7;
/// A bus reset was detected.
pub(super) const GINT_USBRST: u32 = 1 << 12;
/// Speed enumeration finished, so `DSTS.ENUMSPD` is valid.
pub(super) const GINT_ENUMDNE: u32 = 1 << 13;
/// Some `IN` endpoint has an unmasked interrupt. Read-only: clear `DIEPINTn`.
pub(super) const GINT_IEPINT: u32 = 1 << 18;
/// Some `OUT` endpoint has an unmasked interrupt. Read-only: clear `DOEPINTn`.
pub(super) const GINT_OEPINT: u32 = 1 << 19;
/// The non-periodic transmit FIFO is empty. Read-only.
const GINT_NPTXFE: u32 = 1 << 5;

// -- GRXSTSP, the device-mode `PKTSTS` encoding (RM0090 §34.15.2) -----------

/// An `OUT` data packet is in the FIFO behind this word. Numerically the same
/// code an `IN` data packet has in host mode, which is not a coincidence: it is
/// one FIFO and one encoding, read from whichever side is receiving.
const PKTSTS_OUT_DATA: u32 = PKTSTS_IN_DATA;
/// The `OUT` transfer on this endpoint completed. No bytes follow.
const PKTSTS_OUT_COMPLETE: u32 = PKTSTS_IN_COMPLETE;
/// A `SETUP` transaction completed. No bytes follow.
const PKTSTS_SETUP_COMPLETE: u32 = 0b0100;
/// The eight bytes of a `SETUP` packet are in the FIFO behind this word.
const PKTSTS_SETUP_DATA: u32 = 0b0110;
/// The frame number this packet arrived in, bits 24:21.
const RXSTS_FRMNUM_SHIFT: u32 = 21;

/// How many endpoints the register map has room for: `DAINT` is sixteen bits
/// each way.
pub const MAX_ENDPOINTS: usize = 16;

/// How many PHY clocks a NAK request takes to become effective in the core,
/// and an endpoint disable to complete once it may: `GINAKEFF`, `GONAKEFF`,
/// `DIEPINTn.INEPNE`, `EPDISD` (see *Things that take effect later*).
///
/// The manuals give no figure, only that each is reported by an interrupt
/// the application waits for rather than by the store. A few PHY clocks is
/// what sampling a request into the PHY's clock domain costs: long enough
/// that the store never answers itself, short enough that a driver polling
/// for the bit sees it within a handful of reads.
pub(super) const NAK_SETTLE_PHY_CLOCKS: u64 = 8;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// One `IN` endpoint: three registers, and the bytes the guest has staged for
/// it by writing its FIFO window.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(super) struct InEndpoint {
    ctl: u32,
    int: u32,
    tsiz: u32,
    /// `DIEPDMAn`: where buffer DMA fetches this endpoint's next byte from.
    /// Advanced as the data moves.
    dma: u32,
    /// The tick `INEPNE` rises at, for an `SNAK` still taking effect.
    nak_at: Option<u64>,
    /// The tick a pending `EPDIS` completes at. `EPDIS` reads back set in
    /// `ctl` until then.
    dis_at: Option<u64>,
    /// Staged, not yet transmitted. A queue for the same reason a host
    /// channel's is: the guest fills it a word at a time and the bus drains it
    /// a packet at a time.
    pub(super) tx: VecDeque<u8>,
}

/// One `OUT` endpoint. No staging of its own: everything received goes into the
/// single shared receive FIFO, which is what makes `GRXSTSP` the only way to
/// find out which endpoint a packet was for.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(super) struct OutEndpoint {
    ctl: u32,
    int: u32,
    tsiz: u32,
    /// `DOEPDMAn`: where buffer DMA stores this endpoint's next byte.
    /// Advanced as the data moves.
    dma: u32,
    /// The tick a pending `EPDIS` completes at, once global `OUT` NAK is
    /// effective. `None` with `EPDIS` set in `ctl` is a disable still waiting
    /// for `GONAKEFF`.
    dis_at: Option<u64>,
}

/// Everything the device half of the core holds.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct DeviceState {
    dcfg: u32,
    dctl: u32,
    diepmsk: u32,
    doepmsk: u32,
    daintmsk: u32,
    dvbusdis: u32,
    dvbuspulse: u32,
    diepempmsk: u32,
    /// `DIEPTXFn` for *n* ≥ 1. Index zero is unused and always reads zero;
    /// endpoint zero's transmit FIFO is sized by `GNPTXFSIZ`.
    dieptxf: [u32; MAX_ENDPOINTS],
    /// `DSTS.FNSOF`: the frame number of the last start-of-frame seen.
    fnsof: u32,
    /// The address the device half is *answering at*, which is not always
    /// `DCFG.DAD`: see [`DeviceState::latch_address`].
    address: u8,
    /// A `SETUP` has arrived on endpoint zero and no `IN` transfer on it has
    /// completed since: a `DAD` written now waits for that `IN`, which is the
    /// status stage if the request was `SET_ADDRESS`
    /// ([`DeviceState::latch_address`]).
    status_due: bool,
    /// Sixteen always, whatever the configured endpoint count is — the same
    /// argument the host channels make: a snapshot's shape must not depend on a
    /// construction property.
    pub(super) din: [InEndpoint; MAX_ENDPOINTS],
    dout: [OutEndpoint; MAX_ENDPOINTS],
    /// The tick `DCTL.SGINAK` takes effect at, while it is on its way.
    ginak_at: Option<u64>,
    /// The tick `DCTL.SGONAK` takes effect at, likewise.
    gonak_at: Option<u64>,
}

impl DeviceState {
    /// The documented reset state of a [`Variant::F4`] block.
    pub(super) fn reset() -> DeviceState {
        DeviceState {
            dcfg: 0,
            dctl: DCTL_RESET_VALUE_F4,
            diepmsk: 0,
            doepmsk: 0,
            daintmsk: 0,
            dvbusdis: 0x0000_17d7,
            dvbuspulse: 0x0000_05b8,
            diepempmsk: 0,
            dieptxf: [0x0200_0400; MAX_ENDPOINTS],
            fnsof: 0,
            address: 0,
            status_due: false,
            din: core::array::from_fn(|_| InEndpoint::default()),
            dout: core::array::from_fn(|_| OutEndpoint::default()),
            ginak_at: None,
            gonak_at: None,
        }
    }

    /// The documented reset state of `variant`'s block.
    pub(super) fn reset_for(variant: Variant) -> DeviceState {
        let mut dev = DeviceState::reset();
        if variant != Variant::F4 {
            // Every core after the F2/F4's comes up soft-disconnected. The
            // BCM2835 keeps the value this model always gave it.
            dev.dctl = DCTL_RESET_VALUE_SDIS;
        }
        if matches!(variant, Variant::L4 | Variant::U5) {
            // RM0351 §47.15.21: "Reset value: Block 1: 0x0200 0400 … Block 2:
            // 0x0200 0600 … Block 3: 0x0200 0800 … Block 4: 0x0200 0A00 …
            // Block 5: 0x0200 0C00" — each FIFO starts where the one before
            // it ends. The part has five; the rest keep the F4's value and
            // are out of reach of a six-endpoint core.
            for (x, slot) in dev.dieptxf.iter_mut().enumerate().take(6).skip(1) {
                *slot = 0x0200_0000 | (0x0200 * (x as u32 + 1));
            }
        }
        if variant == Variant::H7 {
            // RM0433 §57.14.20: the same rule for eight FIFOs, "Block 1:
            // 0x0200 0400" to "Block 8: 0x0200 1200".
            for (x, slot) in dev.dieptxf.iter_mut().enumerate().take(9).skip(1) {
                *slot = 0x0200_0000 | (0x0200 * (x as u32 + 1));
            }
        }
        dev
    }

    /// What a **bus** reset does, as opposed to a core reset (USB 2.0 §9.1.1.3).
    ///
    /// The address goes, every endpoint is disarmed and unstalled, and the
    /// interrupt latches are cleared — but `DCTL` does not, because soft
    /// connect is the *application's* decision and a host resetting the port is
    /// not a reason to fall off the bus.
    fn bus_reset(&mut self) {
        self.dcfg &= !(DCFG_DAD_MASK << DCFG_DAD_SHIFT);
        self.dctl &= !(DCTL_GINSTS | DCTL_GONSTS);
        self.ginak_at = None;
        self.gonak_at = None;
        // A disable still pending goes with the endpoint it was for, and
        // raises nothing (see *Things that take effect later*).
        for ep in &mut self.din {
            ep.ctl &= !(EPCTL_EPENA | EPCTL_EPDIS | EPCTL_STALL | EPCTL_NAKSTS);
            ep.int = 0;
            ep.tsiz = 0;
            ep.tx.clear();
            ep.nak_at = None;
            ep.dis_at = None;
        }
        for ep in &mut self.dout {
            ep.ctl &= !(EPCTL_EPENA | EPCTL_EPDIS | EPCTL_STALL | EPCTL_NAKSTS);
            ep.int = 0;
            ep.tsiz = 0;
            ep.dis_at = None;
        }
        self.fnsof = 0;
        self.address = 0;
        self.status_due = false;
    }

    /// The address the core is answering at.
    fn address(&self) -> DeviceAddress {
        DeviceAddress(self.address)
    }

    /// Start answering at `DCFG.DAD`.
    ///
    /// **When** this happens is the same on both variants: at the end of the
    /// next `IN` transfer on endpoint zero, if a control transfer is under way
    /// ([`DeviceState::status_due`]), and at the `DCFG` write otherwise.
    ///
    /// The first case is the order the reference manuals give firmware —
    /// RM0351 §47.16.5 for the L4 and RM0033/RM0090's OTG_FS "Device
    /// programming model" for the F2/F4, word for word: "Endpoint
    /// initialization on SetAddress command: 1. Program the OTG_FS_DCFG
    /// register with the device address received in the SetAddress command
    /// 2. Program the core to send out a status IN packet" — and USB 2.0
    /// §9.4.6 says what the bus then requires: "The USB device does not
    /// change its device address until after the Status stage of this request
    /// is completed successfully." A core that moved at step 1 would leave
    /// the host's status `IN`, still addressed to the old address, unanswered
    /// (rsemu #98: every F2/F4 enumeration failed at `SET_ADDRESS`).
    ///
    /// The second is a firmware that does it the other way round, arming the
    /// zero-length status `IN` first and writing `DAD` from its `XFRC`
    /// interrupt: the status stage has completed by then, the host has moved
    /// on to the new address, and so does the core, at once. Both orders end
    /// with the device at its new address before the host's next request.
    fn latch_address(&mut self) {
        self.address = ((self.dcfg >> DCFG_DAD_SHIFT) & DCFG_DAD_MASK) as u8;
    }

    /// Drop every endpoint disable still pending, raising nothing: the
    /// endpoints went off the bus before the core got to them.
    fn drop_pending_disables(&mut self) {
        for ep in &mut self.din {
            if ep.ctl & EPCTL_EPDIS != 0 {
                ep.ctl &= !(EPCTL_EPENA | EPCTL_EPDIS);
                ep.dis_at = None;
            }
        }
        for ep in &mut self.dout {
            if ep.ctl & EPCTL_EPDIS != 0 {
                ep.ctl &= !(EPCTL_EPENA | EPCTL_EPDIS);
                ep.dis_at = None;
            }
        }
    }

    /// The earliest tick something set in motion by a store takes effect at,
    /// if anything is.
    pub(super) fn next_due(&self) -> Option<u64> {
        let mut due = [self.ginak_at, self.gonak_at].into_iter().flatten().min();
        for ep in &self.din {
            for at in [ep.nak_at, ep.dis_at].into_iter().flatten() {
                due = Some(due.map_or(at, |d| d.min(at)));
            }
        }
        for at in self.dout.iter().filter_map(|ep| ep.dis_at) {
            due = Some(due.map_or(at, |d| d.min(at)));
        }
        due
    }

    /// Let everything due by `now` take effect. `settle` is how many ticks
    /// [`NAK_SETTLE_PHY_CLOCKS`] is.
    ///
    /// The global `OUT` NAK first: an `OUT` disable that was waiting for it
    /// completes `settle` after it, not at the same tick.
    pub(super) fn fire(&mut self, now: u64, settle: u64) {
        if self.ginak_at.is_some_and(|at| at <= now) {
            self.ginak_at = None;
            self.dctl |= DCTL_GINSTS;
        }
        if self.gonak_at.is_some_and(|at| at <= now) {
            self.gonak_at = None;
            self.dctl |= DCTL_GONSTS;
            let when = now.saturating_add(settle);
            for ep in &mut self.dout {
                if ep.ctl & EPCTL_EPDIS != 0 && ep.dis_at.is_none() {
                    ep.dis_at = Some(when);
                }
            }
        }
        for ep in &mut self.din {
            if ep.nak_at.is_some_and(|at| at <= now) {
                ep.nak_at = None;
                ep.int |= DIEPINT_INEPNE;
            }
            if ep.dis_at.is_some_and(|at| at <= now) {
                // "The core clears this bit before setting the Endpoint
                // disabled interrupt."
                ep.dis_at = None;
                ep.ctl &= !(EPCTL_EPENA | EPCTL_EPDIS);
                ep.int |= DIEPINT_EPDISD;
            }
        }
        for ep in &mut self.dout {
            if ep.dis_at.is_some_and(|at| at <= now) {
                ep.dis_at = None;
                ep.ctl &= !(EPCTL_EPENA | EPCTL_EPDIS);
                ep.int |= DOEPINT_EPDISD;
            }
        }
    }
}

/// Carry over what an STM32L47x/L48x core soft reset leaves alone in the
/// device block: "DSPD bit in OTG_DCFG" and "SDIS bit in OTG_DCTL" (RM0351
/// §47.15.5).
pub(super) fn keep_across_core_reset(fresh: &mut DeviceState, old: &DeviceState) {
    fresh.dcfg = (fresh.dcfg & !DCFG_DSPD_MASK) | (old.dcfg & DCFG_DSPD_MASK);
    fresh.dctl = (fresh.dctl & !DCTL_SDIS) | (old.dctl & DCTL_SDIS);
}

/// `GRSTCTL.TXFFLSH` in device mode: empty transmit FIFO `which`, or every
/// one of them for `0x10` (RM0351 §47.15.5, `TXFNUM`).
///
/// A FIFO number is an endpoint number here: this model stages each `IN`
/// endpoint's bytes behind its own access window and does not follow
/// `DIEPCTLn.TXFNUM`, which firmware sets to the endpoint's own number.
pub(super) fn flush_tx(state: &mut State, which: u32) {
    if which == 0x10 {
        for ep in &mut state.dev.din {
            ep.tx.clear();
        }
    } else if let Some(ep) = state.dev.din.get_mut(which as usize) {
        ep.tx.clear();
    }
}

/// `DIEPCTL0.MPSIZ` is an *encoding*, not a number (RM0090): `00b` is 64 bytes,
/// and each step down halves it.
fn ep0_packet_size(ctl: u32) -> u32 {
    match ctl & 0x3 {
        0 => 64,
        1 => 32,
        2 => 16,
        _ => 8,
    }
}

/// What one endpoint's `wMaxPacketSize` is, in bytes.
fn packet_size(endpoint: usize, ctl: u32) -> u32 {
    if endpoint == 0 {
        ep0_packet_size(ctl)
    } else {
        (ctl & EPCTL_MPSIZ_MASK).max(1)
    }
}

/// `XFRSIZ`, whose field is narrower on endpoint zero.
fn xfrsiz(endpoint: usize, tsiz: u32) -> u32 {
    if endpoint == 0 {
        tsiz & DTSIZ0_XFRSIZ_MASK
    } else {
        tsiz & DTSIZ_XFRSIZ_MASK
    }
}

/// The `PKTCNT` field's mask for one endpoint and direction: two bits on
/// endpoint zero's `IN` side, one on its `OUT` side, ten elsewhere.
fn pktcnt_mask(endpoint: usize, dir_in: bool) -> u32 {
    match (endpoint, dir_in) {
        (0, true) => DIEPTSIZ0_PKTCNT_MASK,
        (0, false) => DOEPTSIZ0_PKTCNT_MASK,
        _ => DTSIZ_PKTCNT_MASK,
    }
}

/// `PKTCNT`, whose field is narrower on endpoint zero; `dir_in` picks
/// `DIEPTSIZn` over `DOEPTSIZn`.
fn pktcnt(endpoint: usize, dir_in: bool, tsiz: u32) -> u32 {
    (tsiz >> DTSIZ_PKTCNT_SHIFT) & pktcnt_mask(endpoint, dir_in)
}

/// Rewrite `XFRSIZ` and `PKTCNT` in one go, honouring the narrower fields of
/// endpoint zero.
fn set_counts(endpoint: usize, dir_in: bool, tsiz: u32, bytes: u32, packets: u32) -> u32 {
    let xmask = if endpoint == 0 {
        DTSIZ0_XFRSIZ_MASK
    } else {
        DTSIZ_XFRSIZ_MASK
    };
    let pmask = pktcnt_mask(endpoint, dir_in);
    let cleared = tsiz & !(xmask | (pmask << DTSIZ_PKTCNT_SHIFT));
    cleared | (bytes & xmask) | ((packets & pmask) << DTSIZ_PKTCNT_SHIFT)
}

// ---------------------------------------------------------------------------
// The register file
// ---------------------------------------------------------------------------

/// Read one device-mode register.
pub(super) fn read(core: &Dwc2, state: &State, offset: u64) -> u32 {
    let endpoints = usize::from(core.params().endpoints);
    let dev = &state.dev;

    if (DIEP_BASE..DOEP_BASE).contains(&offset) {
        let index = ((offset - DIEP_BASE) / EP_STRIDE) as usize;
        if index >= endpoints {
            return 0;
        }
        let ep = &dev.din[index];
        return match (offset - DIEP_BASE) % EP_STRIDE {
            0x00 => in_ctl(index, ep.ctl),
            0x08 => in_int(ep),
            0x10 => ep.tsiz,
            // `DIEPDMAn`, on a core with device buffer DMA.
            0x14 if core.variant().has_device_dma() => ep.dma,
            // `DTXFSTSn`: how many words of this endpoint's transmit FIFO are
            // free. The guest polls it before pushing a packet.
            0x18 => tx_free(core, state, index),
            _ => 0,
        };
    }

    if (DOEP_BASE..super::DEVICE_END).contains(&offset) {
        let index = ((offset - DOEP_BASE) / EP_STRIDE) as usize;
        if index >= endpoints {
            return 0;
        }
        let ep = &dev.dout[index];
        return match (offset - DOEP_BASE) % EP_STRIDE {
            0x00 => out_ctl(index, ep.ctl, dev.din[0].ctl),
            0x08 => ep.int & DOEPINT_MASK,
            0x10 => ep.tsiz,
            // `DOEPDMAn`, likewise.
            0x14 if core.variant().has_device_dma() => ep.dma,
            _ => 0,
        };
    }

    match offset {
        DCFG => dev.dcfg & DCFG_WRITABLE,
        DCTL => dev.dctl & (DCTL_WRITABLE | DCTL_GINSTS | DCTL_GONSTS),
        DSTS => {
            let mut value = enumerated_speed(core, dev) << DSTS_ENUMSPD_SHIFT;
            value |= (dev.fnsof & 0x3fff) << DSTS_FNSOF_SHIFT;
            // `SUSPSTS` is never set: see the module docs.
            value & !DSTS_SUSPSTS
        }
        DIEPMSK => dev.diepmsk & DIEPINT_MASK,
        DOEPMSK => dev.doepmsk & DOEPINT_MASK,
        DAINT => daint(core, state),
        DAINTMSK => dev.daintmsk,
        DVBUSDIS => dev.dvbusdis & 0xffff,
        DVBUSPULSE => dev.dvbuspulse & 0xfff,
        DIEPEMPMSK => dev.diepempmsk & 0xffff,
        _ => 0,
    }
}

/// Write one device-mode register.
///
/// Returns whether the write changed something the fabric has to be told about
/// — which is only ever soft connect.
pub(super) fn write(core: &Dwc2, state: &mut State, offset: u64, value: u32) -> bool {
    let endpoints = usize::from(core.params().endpoints);

    if (DIEP_BASE..DOEP_BASE).contains(&offset) {
        let index = ((offset - DIEP_BASE) / EP_STRIDE) as usize;
        if index < endpoints {
            let register = (offset - DIEP_BASE) % EP_STRIDE;
            write_in_endpoint(core, state, index, register, value);
        }
        return false;
    }

    if (DOEP_BASE..super::DEVICE_END).contains(&offset) {
        let index = ((offset - DOEP_BASE) / EP_STRIDE) as usize;
        if index < endpoints {
            let register = (offset - DOEP_BASE) % EP_STRIDE;
            write_out_endpoint(core, state, index, register, value);
        }
        return false;
    }

    let due = state.ticks.saturating_add(settle_ticks(core));
    let dev = &mut state.dev;
    match offset {
        DCFG => {
            dev.dcfg = value & DCFG_WRITABLE;
            if !dev.status_due {
                dev.latch_address();
            }
        }
        DCTL => {
            let was = dev.dctl;
            dev.dctl = (dev.dctl & (DCTL_GINSTS | DCTL_GONSTS)) | (value & DCTL_WRITABLE);
            // The four self-clearing NAK controls, acted on and not stored. A
            // set takes effect later ([`DeviceState::fire`]); a clear at once,
            // taking a set still on its way with it.
            if value & DCTL_SGINAK != 0 && dev.dctl & DCTL_GINSTS == 0 && dev.ginak_at.is_none() {
                dev.ginak_at = Some(due);
            }
            if value & DCTL_CGINAK != 0 {
                dev.dctl &= !DCTL_GINSTS;
                dev.ginak_at = None;
            }
            if value & DCTL_SGONAK != 0 && dev.dctl & DCTL_GONSTS == 0 && dev.gonak_at.is_none() {
                dev.gonak_at = Some(due);
            }
            if value & DCTL_CGONAK != 0 {
                dev.dctl &= !DCTL_GONSTS;
                dev.gonak_at = None;
            }
            if was & DCTL_SDIS == 0 && dev.dctl & DCTL_SDIS != 0 {
                // Off the bus: no endpoint has anything left to disable.
                dev.drop_pending_disables();
            }
            return (was ^ dev.dctl) & DCTL_SDIS != 0;
        }
        DIEPMSK => dev.diepmsk = value & DIEPINT_MASK,
        DOEPMSK => dev.doepmsk = value & DOEPINT_MASK,
        DAINTMSK => dev.daintmsk = value,
        DVBUSDIS => dev.dvbusdis = value & 0xffff,
        DVBUSPULSE => dev.dvbuspulse = value & 0xfff,
        DIEPEMPMSK => dev.diepempmsk = value & 0xffff,
        // `DAINT` and `DSTS` are read-only, and so is anything reserved.
        _ => {}
    }
    false
}

/// `DIEPTXFn`, which lives in the *global* register block rather than either
/// role's — RM0090 puts it at `+0x104`, immediately after the host's
/// `HPTXFSIZ`. Returns `None` for an offset that is not one of them.
pub(super) fn tx_fifo_register(core: &Dwc2, offset: u64) -> Option<usize> {
    let endpoints = u64::from(core.params().endpoints);
    if endpoints < 2 || !(DIEPTXF_BASE..DIEPTXF_BASE + (endpoints - 1) * 4).contains(&offset) {
        return None;
    }
    Some(((offset - DIEPTXF_BASE) / 4 + 1) as usize)
}

/// Read `DIEPTXFn`.
pub(super) fn read_tx_fifo(state: &State, endpoint: usize) -> u32 {
    state.dev.dieptxf.get(endpoint).copied().unwrap_or(0)
}

/// Write `DIEPTXFn`.
pub(super) fn write_tx_fifo(state: &mut State, endpoint: usize, value: u32) {
    if let Some(slot) = state.dev.dieptxf.get_mut(endpoint) {
        *slot = value;
    }
}

/// `DIEPCTLn` as the guest reads it. `USBAEP` is read-only and set on endpoint
/// zero, which is always active; `EPTYP` is read-only there too, and is
/// `00b` — control, the only thing endpoint zero may be.
fn in_ctl(endpoint: usize, ctl: u32) -> u32 {
    let mut value = ctl;
    if endpoint == 0 {
        value |= EPCTL_USBAEP;
        value &= !(0x3 << EPCTL_EPTYP_SHIFT);
        value = (value & !EPCTL_MPSIZ_MASK) | (ctl & 0x3);
    }
    value
}

/// `DOEPCTLn` as the guest reads it. On endpoint zero `MPSIZ` is read-only and
/// *mirrors `DIEPCTL0`'s* — one control endpoint, one packet size.
fn out_ctl(endpoint: usize, ctl: u32, diepctl0: u32) -> u32 {
    let mut value = ctl;
    if endpoint == 0 {
        value |= EPCTL_USBAEP;
        value &= !(0x3 << EPCTL_EPTYP_SHIFT);
        value = (value & !EPCTL_MPSIZ_MASK) | (diepctl0 & 0x3);
        // `EPDIS` is read-only on `DOEPCTL0`: the default pipe cannot be
        // disabled, only stalled.
        value &= !EPCTL_EPDIS;
    }
    value
}

/// `DIEPINTn` as the guest reads it: the latched bits, plus the derived
/// `TXFE`.
fn in_int(ep: &InEndpoint) -> u32 {
    let mut value = ep.int & DIEPINT_W1C;
    if ep.tx.is_empty() {
        value |= DIEPINT_TXFE;
    }
    value
}

/// How many domain ticks [`NAK_SETTLE_PHY_CLOCKS`] is on this core.
pub(super) fn settle_ticks(core: &Dwc2) -> u64 {
    NAK_SETTLE_PHY_CLOCKS.saturating_mul(core.params().phy_ticks)
}

/// Whether a store to endpoint `index`'s control register has just
/// deactivated it with a disable still pending: `USBAEP` clear, on an
/// endpoint other than zero (whose `USBAEP` is read-only and set).
fn deactivated_mid_disable(index: usize, ctl: u32) -> bool {
    index != 0 && ctl & EPCTL_EPDIS != 0 && ctl & EPCTL_USBAEP == 0
}

fn write_in_endpoint(core: &Dwc2, state: &mut State, index: usize, register: u64, value: u32) {
    let due = state.ticks.saturating_add(settle_ticks(core));
    let ep = &mut state.dev.din[index];
    match register {
        0x00 => {
            let stored = ep.ctl & (EPCTL_EPENA | EPCTL_EPDIS | EPCTL_NAKSTS);
            ep.ctl = stored | (value & EPCTL_WRITABLE);
            if value & EPCTL_CNAK != 0 {
                // "INEPNE … can be cleared when the application clears the IN
                // endpoint NAK by writing to CNAK".
                ep.ctl &= !EPCTL_NAKSTS;
                ep.nak_at = None;
                ep.int &= !DIEPINT_INEPNE;
            }
            if value & EPCTL_SNAK != 0 {
                ep.ctl |= EPCTL_NAKSTS;
                if ep.nak_at.is_none() {
                    ep.nak_at = Some(due);
                }
            }
            // `SD0PID` and `SODDFRM` are accepted and not stored: they select
            // a data toggle and a frame parity, and this fabric carries neither
            // on an endpoint transaction.
            if value & EPCTL_EPENA != 0 {
                ep.ctl |= EPCTL_EPENA;
            }
            if value & EPCTL_EPDIS != 0 && ep.ctl & (EPCTL_EPENA | EPCTL_EPDIS) == EPCTL_EPENA {
                // Not inside the store: the core clears `EPDIS`/`EPENA` and
                // raises `EPDISD` once the endpoint's NAK has taken effect
                // ([`DeviceState::fire`]).
                ep.ctl |= EPCTL_EPDIS;
                ep.dis_at = Some(ep.nak_at.map_or(due, |at| at.max(due)));
            }
            if deactivated_mid_disable(index, ep.ctl) {
                ep.ctl &= !(EPCTL_EPENA | EPCTL_EPDIS);
                ep.dis_at = None;
            }
        }
        0x08 => ep.int &= !(value & DIEPINT_W1C),
        0x10 => ep.tsiz = value,
        // All 32 bits: "DMAADDR[31:0]", every one `rw` (RM0433 §57.14.58),
        // and `USB_D_DMAADDR0`'s "bitpos: [32:0]" in ESP-IDF's `usb_reg.h`.
        0x14 if core.variant().has_device_dma() => ep.dma = value,
        _ => {}
    }
}

fn write_out_endpoint(core: &Dwc2, state: &mut State, index: usize, register: u64, value: u32) {
    let due = state.ticks.saturating_add(settle_ticks(core));
    let global_nak = state.dev.dctl & DCTL_GONSTS != 0;
    let ep = &mut state.dev.dout[index];
    match register {
        0x00 => {
            let stored = ep.ctl & (EPCTL_EPENA | EPCTL_EPDIS | EPCTL_NAKSTS);
            ep.ctl = stored | (value & EPCTL_WRITABLE);
            if value & EPCTL_CNAK != 0 {
                ep.ctl &= !EPCTL_NAKSTS;
            }
            if value & EPCTL_SNAK != 0 {
                ep.ctl |= EPCTL_NAKSTS;
            }
            if value & EPCTL_EPENA != 0 {
                ep.ctl |= EPCTL_EPENA;
            }
            // `EPDIS` is read-only on `DOEPCTL0`.
            if value & EPCTL_EPDIS != 0
                && index != 0
                && ep.ctl & (EPCTL_EPENA | EPCTL_EPDIS) == EPCTL_EPENA
            {
                // Not inside the store, and not at all until global `OUT` NAK
                // is in effect: *Disabling an OUT endpoint* sets `SGONAK` and
                // waits for `GONAKEFF` first. A firmware that never does keeps
                // the disable pending ([`DeviceState::fire`]).
                ep.ctl |= EPCTL_EPDIS;
                ep.dis_at = global_nak.then_some(due);
            }
            if deactivated_mid_disable(index, ep.ctl) {
                ep.ctl &= !(EPCTL_EPENA | EPCTL_EPDIS);
                ep.dis_at = None;
            }
        }
        0x08 => ep.int &= !(value & DOEPINT_MASK),
        0x10 => ep.tsiz = value,
        // All 32 bits, as `DIEPDMAn` (RM0433 §57.14.64).
        0x14 if core.variant().has_device_dma() => ep.dma = value,
        _ => {}
    }
}

// ---------------------------------------------------------------------------
// FIFO sizing
// ---------------------------------------------------------------------------

/// How deep endpoint `endpoint`'s transmit FIFO is, in words, clamped to the
/// dedicated RAM the part actually has.
pub(super) fn tx_depth(core: &Dwc2, state: &State, endpoint: usize) -> u32 {
    let raw = if endpoint == 0 {
        state.gnptxfsiz >> super::FIFO_DEPTH_SHIFT
    } else {
        state.dev.dieptxf.get(endpoint).copied().unwrap_or(0) >> super::FIFO_DEPTH_SHIFT
    };
    (raw & super::FIFO_DEPTH_MASK).min(core.params().fifo_words)
}

/// How many words of that FIFO are free — which is `DTXFSTSn`.
fn tx_free(core: &Dwc2, state: &State, endpoint: usize) -> u32 {
    let used = words_of(state.dev.din[endpoint].tx.len());
    tx_depth(core, state, endpoint).saturating_sub(used)
}

/// Push one word into endpoint `endpoint`'s transmit FIFO. A FIFO that is full
/// drops what does not fit — the only thing a fixed amount of RAM can do, and
/// what bounds this against a guest that writes for ever.
pub(super) fn push_word(core: &Dwc2, state: &mut State, endpoint: usize, value: u32) {
    if endpoint >= usize::from(core.params().endpoints) {
        return;
    }
    if tx_free(core, state, endpoint) == 0 {
        return;
    }
    state.dev.din[endpoint].tx.extend(value.to_le_bytes());
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------

/// One `IN` endpoint's interrupt bits, after its masks.
///
/// `TXFE` is masked by `DIEPEMPMSK` rather than by `DIEPMSK`, which is the one
/// thing about this tree that is not obvious from the register names.
fn in_pending(state: &State, index: usize) -> u32 {
    let dev = &state.dev;
    let mut mask = dev.diepmsk & !DIEPINT_TXFE;
    if dev.diepempmsk & (1u32 << index) != 0 {
        mask |= DIEPINT_TXFE;
    }
    in_int(&dev.din[index]) & mask
}

/// One `OUT` endpoint's interrupt bits, after `DOEPMSK`.
fn out_pending(state: &State, index: usize) -> u32 {
    state.dev.dout[index].int & state.dev.doepmsk & DOEPINT_MASK
}

/// `DAINT`: which endpoints have an unmasked interrupt. `IN` in the low half,
/// `OUT` in the high one.
pub(super) fn daint(core: &Dwc2, state: &State) -> u32 {
    let mut bits = 0;
    for index in 0..usize::from(core.params().endpoints) {
        if in_pending(state, index) != 0 {
            bits |= 1u32 << index;
        }
        if out_pending(state, index) != 0 {
            bits |= 1u32 << (index + 16);
        }
    }
    bits
}

/// The bits device mode contributes to `GINTSTS`.
pub(super) fn gintsts(core: &Dwc2, state: &State) -> u32 {
    let mut value = 0;
    let pending = daint(core, state) & state.dev.daintmsk;
    if pending & 0x0000_ffff != 0 {
        value |= GINT_IEPINT;
    }
    if pending & 0xffff_0000 != 0 {
        value |= GINT_OEPINT;
    }
    if state.dev.dctl & DCTL_GINSTS != 0 {
        value |= GINT_GINAKEFF;
    }
    if state.dev.dctl & DCTL_GONSTS != 0 {
        value |= GINT_GONAKEFF;
    }
    if state.dev.din[0].tx.is_empty() {
        value |= GINT_NPTXFE;
    }
    value
}

/// `DSTS.ENUMSPD` — what the core says it enumerated at.
fn enumerated_speed(core: &Dwc2, dev: &DeviceState) -> u32 {
    match speed_of(core, dev) {
        Speed::High => DSPD_HIGH,
        Speed::Low => DSPD_LOW,
        Speed::Full if core.params().max_speed == Speed::High => DSPD_FULL_HS_PHY,
        Speed::Full => DSPD_FULL_FS_PHY,
    }
}

/// How fast this core signals: what its firmware asked for in `DCFG.DSPD`, but
/// never faster than the transceiver the board gave it.
fn speed_of(core: &Dwc2, dev: &DeviceState) -> Speed {
    let asked = match dev.dcfg & DCFG_DSPD_MASK {
        DSPD_HIGH => Speed::High,
        DSPD_LOW => Speed::Low,
        DSPD_FULL_HS_PHY | DSPD_FULL_FS_PHY => Speed::Full,
        _ => Speed::Full,
    };
    asked.min(core.params().max_speed)
}

// ---------------------------------------------------------------------------
// Snapshot
// ---------------------------------------------------------------------------

/// Serialize the device half.
///
/// # Errors
///
/// Whatever the sink refuses.
pub(super) fn save<S: Sink + ?Sized>(dev: &DeviceState, w: &mut S) -> Result<()> {
    w.write_u32(dev.dcfg)?;
    w.write_u32(dev.dctl)?;
    w.write_u32(dev.diepmsk)?;
    w.write_u32(dev.doepmsk)?;
    w.write_u32(dev.daintmsk)?;
    w.write_u32(dev.dvbusdis)?;
    w.write_u32(dev.dvbuspulse)?;
    w.write_u32(dev.diepempmsk)?;
    w.write_u32(dev.fnsof)?;
    w.write_seq_len(MAX_ENDPOINTS as u64)?;
    for value in &dev.dieptxf {
        w.write_u32(*value)?;
    }
    w.write_seq_len(MAX_ENDPOINTS as u64)?;
    for ep in &dev.din {
        w.write_u32(ep.ctl)?;
        w.write_u32(ep.int)?;
        w.write_u32(ep.tsiz)?;
        let staged: Vec<u8> = ep.tx.iter().copied().collect();
        w.write_bytes(&staged)?;
    }
    w.write_seq_len(MAX_ENDPOINTS as u64)?;
    for ep in &dev.dout {
        w.write_u32(ep.ctl)?;
        w.write_u32(ep.int)?;
        w.write_u32(ep.tsiz)?;
    }
    // Version 3.
    w.write_u32(u32::from(dev.address))?;
    // Version 4.
    w.write_u32(u32::from(dev.status_due))?;
    Ok(())
}

/// What a version 3 chunk's upgrade step writes for `status_due`: not a value
/// a version 4 build saves, so [`load`] can tell it apart and resolve it by
/// the variant.
pub(super) const STATUS_DUE_FROM_V3: u32 = 2;

/// Restore what [`save`] wrote, for a core of `variant`.
///
/// # Errors
///
/// [`Error::State`] for a truncated or malformed chunk.
pub(super) fn load<'a, S: Source<'a> + ?Sized>(r: &mut S, variant: Variant) -> Result<DeviceState> {
    let mut dev = DeviceState {
        dcfg: r.read_u32()?,
        dctl: r.read_u32()?,
        diepmsk: r.read_u32()?,
        doepmsk: r.read_u32()?,
        daintmsk: r.read_u32()?,
        dvbusdis: r.read_u32()?,
        dvbuspulse: r.read_u32()?,
        diepempmsk: r.read_u32()?,
        fnsof: r.read_u32()?,
        address: 0,
        status_due: false,
        dieptxf: [0; MAX_ENDPOINTS],
        din: core::array::from_fn(|_| InEndpoint::default()),
        dout: core::array::from_fn(|_| OutEndpoint::default()),
        ginak_at: None,
        gonak_at: None,
    };

    let count = r.read_seq_len(4)?;
    if count != MAX_ENDPOINTS as u64 {
        return Err(Error::State(alloc::format!(
            "usb.dwc2: a snapshot with {count} transmit FIFOs, not {MAX_ENDPOINTS}"
        )));
    }
    for slot in &mut dev.dieptxf {
        *slot = r.read_u32()?;
    }

    let count = r.read_seq_len(16)?;
    if count != MAX_ENDPOINTS as u64 {
        return Err(Error::State(alloc::format!(
            "usb.dwc2: a snapshot with {count} IN endpoints, not {MAX_ENDPOINTS}"
        )));
    }
    for ep in &mut dev.din {
        ep.ctl = r.read_u32()?;
        ep.int = r.read_u32()?;
        ep.tsiz = r.read_u32()?;
        ep.tx = r.read_bytes()?.iter().copied().collect();
    }

    let count = r.read_seq_len(12)?;
    if count != MAX_ENDPOINTS as u64 {
        return Err(Error::State(alloc::format!(
            "usb.dwc2: a snapshot with {count} OUT endpoints, not {MAX_ENDPOINTS}"
        )));
    }
    for ep in &mut dev.dout {
        ep.ctl = r.read_u32()?;
        ep.int = r.read_u32()?;
        ep.tsiz = r.read_u32()?;
    }
    // Seven bits on the wire (USB 2.0 §8.3.2.1), so seven here whatever the
    // chunk says.
    dev.address = (r.read_u32()? & DCFG_DAD_MASK) as u8;
    dev.status_due = match r.read_u32()? {
        0 => false,
        1 => true,
        // Before version 4 the variant decided: an F4 moved at every `DCFG`
        // write and an L4 at the next endpoint-zero `IN`, which is what
        // `status_due` clear and set reproduce exactly.
        STATUS_DUE_FROM_V3 => matches!(variant, Variant::L4 | Variant::U5),
        other => {
            return Err(Error::State(alloc::format!(
                "usb.dwc2: a pending status stage of {other}, not a flag"
            )));
        }
    };
    Ok(dev)
}

// ---------------------------------------------------------------------------
// The gadget: this core, as something on somebody else's bus
// ---------------------------------------------------------------------------

/// The core in device mode, seen from the bus.
///
/// A separate object rather than an `impl` on [`Dwc2`] itself so that plugging
/// it into a [`UsbBus`](crate::bus::usb::UsbBus) does not make a reference
/// cycle: the bus holds this, this holds a [`Weak`] back to the core, and the
/// core holds the bus. Nothing keeps anything else alive after the machine is
/// dropped.
pub struct Dwc2Gadget {
    core: Weak<Dwc2>,
}

impl fmt::Debug for Dwc2Gadget {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Dwc2Gadget")
            .field("live", &(self.core.strong_count() > 0))
            .finish()
    }
}

impl Dwc2Gadget {
    /// The gadget half of `core`.
    #[must_use]
    pub(super) fn new(core: Weak<Dwc2>) -> Dwc2Gadget {
        Dwc2Gadget { core }
    }
}

impl UsbDevice for Dwc2Gadget {
    fn speed(&self) -> Speed {
        match self.core.upgrade() {
            Some(core) => {
                let state = core.state.lock();
                speed_of(&core, &state.dev)
            }
            None => Speed::Full,
        }
    }

    fn address(&self) -> DeviceAddress {
        match self.core.upgrade() {
            Some(core) => {
                let state = core.state.lock();
                state.dev.address()
            }
            None => DeviceAddress::DEFAULT,
        }
    }

    /// The host reset the port. `GINTSTS.USBRST` and then `ENUMDNE`, which is
    /// the pair a gadget driver's interrupt handler is written around.
    ///
    /// Both at once, because this model has no reset *duration*: on silicon
    /// they are microseconds apart, with the speed negotiation in between, and
    /// there is nothing in this fabric for that interval to contain. A driver
    /// that handles them in one pass of its handler and a driver that takes two
    /// interrupts both work.
    fn bus_reset(&self) {
        let Some(core) = self.core.upgrade() else {
            return;
        };
        if !core.clock_gate().live() {
            // No clock: nothing in the block can latch the event.
            return;
        }
        {
            let mut state = core.state.lock();
            state.dev.bus_reset();
            state.rx.clear();
            state.gintsts |= GINT_USBRST | GINT_ENUMDNE;
        }
        core.refresh_irq();
    }

    fn start_of_frame(&self, frame: u16) {
        let Some(core) = self.core.upgrade() else {
            return;
        };
        if !core.clock_gate().live() {
            return;
        }
        {
            let mut state = core.state.lock();
            state.dev.fnsof = u32::from(frame) & 0x3fff;
            state.gintsts |= super::GINT_SOF;
        }
        core.refresh_irq();
    }

    fn setup(&self, endpoint: u8, packet: SetupPacket) -> Status {
        let Some(core) = self.core.upgrade() else {
            return Status::NoDevice;
        };
        if !core.clock_gate().live() {
            // A core with no clock answers no token: the host sees silence.
            return Status::NoDevice;
        }
        let status = {
            let mut state = core.state.lock();
            accept_setup(&core, &mut state, endpoint, packet)
        };
        drain(&core);
        core.refresh_irq();
        status
    }

    fn transfer_in(&self, endpoint: u8, dst: &mut [u8]) -> Completion {
        let Some(core) = self.core.upgrade() else {
            return Completion::absent();
        };
        if !core.clock_gate().live() {
            return Completion::absent();
        }
        let completion = answer_in_any(&core, endpoint, dst, true);
        core.refresh_irq();
        completion
    }

    fn transfer_out(&self, endpoint: u8, src: &[u8]) -> Completion {
        let Some(core) = self.core.upgrade() else {
            return Completion::absent();
        };
        if !core.clock_gate().live() {
            return Completion::absent();
        }
        let completion = {
            let mut state = core.state.lock();
            accept_out(&core, &mut state, endpoint, src)
        };
        drain(&core);
        core.refresh_irq();
        completion
    }

    /// The debug path: what the next `IN` would produce, with nothing drained
    /// and no interrupt raised.
    fn peek_in(&self, endpoint: u8, dst: &mut [u8]) -> Completion {
        let Some(core) = self.core.upgrade() else {
            return Completion::absent();
        };
        if !core.clock_gate().live() {
            return Completion::absent();
        }
        answer_in_any(&core, endpoint, dst, false)
    }
}

/// Whether the device half is on the bus at all: device mode selected, and soft
/// connect asserted — and, on a part that has them, the transceiver powered
/// and a B-session valid ([`Variant::L4`]).
pub(super) fn soft_connected(core: &Dwc2, state: &State) -> bool {
    !Dwc2::host_mode(state)
        && state.dev.dctl & DCTL_SDIS == 0
        && core.phy_powered(state)
        && core.b_session_valid(state)
}

/// A `SETUP` transaction arrived.
///
/// §9.2.7: a setup packet is never `NAK`ed and never `STALL`ed, so the only
/// refusal here is a receive FIFO with no room for it — which on silicon is a
/// packet the core simply cannot take, and is reported the only way this fabric
/// can report it.
fn accept_setup(core: &Dwc2, state: &mut State, endpoint: u8, packet: SetupPacket) -> Status {
    if !soft_connected(core, state) {
        return Status::NoDevice;
    }
    let index = usize::from(endpoint & 0x0f);
    if index >= usize::from(core.params().endpoints) {
        return Status::Stall;
    }

    let depth = core.rx_depth(state);
    // The eight bytes plus their status word, and then the completion word.
    let need = 1 + words_of(SetupPacket::SIZE as usize) + 1;
    if state.rx.words().saturating_add(need) > depth {
        return Status::Nak;
    }

    let frame = state.dev.fnsof & 0xf;
    let bytes = packet.encode();
    state.rx.queue.push_back(RxPacket {
        status: (index as u32)
            | ((SetupPacket::SIZE as u32) << RXSTS_BCNT_SHIFT)
            | (DPID_DATA0 << RXSTS_DPID_SHIFT)
            | (PKTSTS_SETUP_DATA << RXSTS_PKTSTS_SHIFT)
            | (frame << RXSTS_FRMNUM_SHIFT),
        data: bytes.to_vec(),
    });
    state.rx.queue.push_back(RxPacket {
        status: (index as u32)
            | (DPID_DATA0 << RXSTS_DPID_SHIFT)
            | (PKTSTS_SETUP_COMPLETE << RXSTS_PKTSTS_SHIFT)
            | (frame << RXSTS_FRMNUM_SHIFT),
        data: Vec::new(),
    });

    // `STUP` follows the "setup stage done" word out of the FIFO
    // ([`status_popped`]).
    let ep = &mut state.dev.dout[index];
    // `STUPCNT` counts down as setup packets land, and stops at zero.
    let stupcnt = (ep.tsiz >> DTSIZ0_STUPCNT_SHIFT) & 0x3;
    ep.tsiz = (ep.tsiz & !(0x3 << DTSIZ0_STUPCNT_SHIFT))
        | (stupcnt.saturating_sub(1) << DTSIZ0_STUPCNT_SHIFT);
    // A setup packet ends whatever this control pipe was doing: a stall armed
    // for the previous request does not survive into the next one (§9.2.7 — the
    // condition on a control endpoint is cleared by the next `SETUP`, which is
    // why a host does not have to send `CLEAR_FEATURE` after a request the
    // device refused).
    state.dev.din[index].ctl &= !EPCTL_STALL;
    state.dev.dout[index].ctl &= !EPCTL_STALL;
    if index == 0 {
        // A control transfer has begun: a `DAD` written before its next
        // `IN` completes is answered at only after it
        // ([`DeviceState::latch_address`]).
        state.dev.status_due = true;
    }
    Status::Ack
}

/// An `IN` endpoint ready to send one packet: what [`check_in`] found.
struct InReady {
    index: usize,
    /// The packet's length: the endpoint's packet size, or what is left.
    want: usize,
    /// `XFRSIZ` before this packet.
    remaining: u32,
    /// `PKTCNT` before this packet.
    packets: u32,
}

/// Whether endpoint `endpoint` will send a packet for an `IN` token, and how
/// long; `Err` is the handshake it answers with instead. Changes nothing.
fn check_in(core: &Dwc2, state: &State, endpoint: u8) -> core::result::Result<InReady, Completion> {
    if !soft_connected(core, state) {
        return Err(Completion::absent());
    }
    let index = usize::from(endpoint & 0x0f);
    if index >= usize::from(core.params().endpoints) {
        return Err(Completion::stall());
    }
    let global_nak = state.dev.dctl & DCTL_GINSTS != 0;
    let (ctl, tsiz) = {
        let ep = &state.dev.din[index];
        (ep.ctl, ep.tsiz)
    };
    if ctl & EPCTL_STALL != 0 {
        return Err(Completion::stall());
    }
    if global_nak || ctl & EPCTL_NAKSTS != 0 || ctl & EPCTL_EPENA == 0 {
        return Err(Completion::nak());
    }
    let packets = pktcnt(index, true, tsiz);
    if packets == 0 {
        return Err(Completion::nak());
    }
    let mps = packet_size(index, ctl);
    let remaining = xfrsiz(index, tsiz);
    Ok(InReady {
        index,
        want: mps.min(remaining) as usize,
        remaining,
        packets,
    })
}

/// The answer to a host that reserved less than the endpoint wants to send.
/// On the wire that is a device sending more than the host will take (USB
/// 2.0 §8.7.4), and the fabric has the handshake for it.
fn babble() -> Completion {
    Completion {
        status: Status::Babble,
        len: 0,
    }
}

/// Retire the packet [`check_in`] found: the counts, `EPENA` and `XFRC` at
/// the end of the transfer, and the address latch on endpoint zero. `DMA`
/// says where the bytes came from — the endpoint's FIFO, whose words go with
/// them, or `DIEPDMAn`, which advances.
fn commit_in(state: &mut State, ready: &InReady, dma: bool) {
    let InReady {
        index,
        want,
        remaining,
        packets,
    } = *ready;
    let ep = &mut state.dev.din[index];
    if dma {
        ep.dma = ep.dma.wrapping_add(want as u32);
    } else {
        // A packet leaves the FIFO in whole words. The FIFO is written in
        // "32-bit words" through its push register (RM0351 §47.4.3) and a
        // driver pushes each packet rounded up — ST's `USB_WritePacket`
        // writes `(len + 3) / 4` of them — so the bytes that pad a packet's
        // last word go with it. Left behind, they would be the first bytes of
        // the next packet: an 18-byte device descriptor would put two stray
        // bytes in front of whatever the endpoint sends next, and `TXFE`
        // would never report the FIFO empty.
        let taken = (words_of(want) as usize * 4).min(ep.tx.len());
        for _ in 0..taken {
            ep.tx.pop_front();
        }
    }
    let left = remaining.saturating_sub(want as u32);
    let packets = packets.saturating_sub(1);
    ep.tsiz = set_counts(index, true, ep.tsiz, left, packets);
    if packets == 0 {
        ep.ctl &= !EPCTL_EPENA;
        ep.int |= DIEPINT_XFRC;
        if index == 0 {
            // The status stage of a `SET_ADDRESS`, if that is what this was;
            // for any other transfer `DAD` has not moved and neither does
            // the address.
            state.dev.latch_address();
            state.dev.status_due = false;
        }
    }
}

/// An `IN` transaction arrived, in whichever mode the core is in.
///
/// `commit` is false for the debug path, which must answer identically and
/// change nothing.
fn answer_in_any(core: &Dwc2, endpoint: u8, dst: &mut [u8], commit: bool) -> Completion {
    let (ready, addr) = {
        let mut state = core.state.lock();
        if !core.device_dma(&state) {
            return answer_in(core, &mut state, endpoint, dst, commit);
        }
        let ready = match check_in(core, &state, endpoint) {
            Ok(ready) => ready,
            Err(completion) => return completion,
        };
        if ready.want > dst.len() {
            return babble();
        }
        let addr = state.dev.din[ready.index].dma;
        (ready, addr)
    };
    // The fetch is made with no register lock held, as every bus-master
    // access of this core is ([`super::dma`]'s lock order). A debug peek
    // reads as a debugger does.
    if !core.dma.read_as(addr, &mut dst[..ready.want], !commit) {
        if commit {
            let mut state = core.state.lock();
            let ep = &mut state.dev.din[ready.index];
            ep.int |= DIEPINT_AHBERR;
            ep.ctl &= !EPCTL_EPENA;
        }
        return Completion::nak();
    }
    if commit {
        let mut state = core.state.lock();
        commit_in(&mut state, &ready, true);
    }
    Completion::ack(ready.want as u64)
}

/// An `IN` transaction arrived in slave mode: the host wants bytes, and they
/// come out of the endpoint's transmit FIFO.
///
/// `commit` is false for the debug path, which must answer identically and
/// change nothing.
fn answer_in(
    core: &Dwc2,
    state: &mut State,
    endpoint: u8,
    dst: &mut [u8],
    commit: bool,
) -> Completion {
    let ready = match check_in(core, state, endpoint) {
        Ok(ready) => ready,
        Err(completion) => return completion,
    };
    let want = ready.want;
    let staged = state.dev.din[ready.index].tx.len();
    if staged < want {
        // The guest has not finished pushing this packet. RM0090 has a name for
        // a token that arrives in that state, and this is it.
        if commit {
            state.dev.din[ready.index].int |= DIEPINT_ITTXFE;
        }
        return Completion::nak();
    }
    if want > dst.len() {
        return babble();
    }

    let data: Vec<u8> = state.dev.din[ready.index]
        .tx
        .iter()
        .copied()
        .take(want)
        .collect();
    dst[..want].copy_from_slice(&data);
    if commit {
        commit_in(state, &ready, false);
    }
    Completion::ack(want as u64)
}

/// The guest popped `status` off `GRXSTSP` (device mode).
///
/// An OUT endpoint's "transfer completed" word raises its `XFRC` only once it
/// leaves the FIFO, after the data words in front of it have been read:
/// RM0090 §34.17.6 (RM0402 the same), "OUT transfer completed pattern … After
/// this entry is popped from the receive FIFO, the core asserts a Transfer
/// Completed interrupt on the specified OUT endpoint". A driver that serves
/// `OEPINT` before `RXFLVL` — ST's HAL checks `OEPINT` first in its IRQ
/// handler — otherwise sees `XFRC` with the packet still in the FIFO and
/// reports a zero-length transfer. The "setup stage done" word works the same
/// way for `STUP` ("After this entry is popped from the receive FIFO, the
/// core asserts a Setup interrupt on the specified control OUT endpoint"):
/// raised early, the same handler served each `SETUP` with the previous
/// request's eight bytes (Ledger Blue bootloaders: `GET_DESCRIPTOR` answered as
/// the `SET_ADDRESS` before it).
pub(super) fn status_popped(state: &mut State, status: u32) {
    let index = (status & 0xf) as usize;
    let Some(ep) = state.dev.dout.get_mut(index) else {
        return;
    };
    match (status >> RXSTS_PKTSTS_SHIFT) & 0xf {
        PKTSTS_OUT_COMPLETE => ep.int |= DOEPINT_XFRC,
        PKTSTS_SETUP_COMPLETE => ep.int |= DOEPINT_STUP,
        _ => {}
    }
}

/// An `OUT` transaction arrived: the host is handing over bytes.
fn accept_out(core: &Dwc2, state: &mut State, endpoint: u8, src: &[u8]) -> Completion {
    if !soft_connected(core, state) {
        return Completion::absent();
    }
    let index = usize::from(endpoint & 0x0f);
    if index >= usize::from(core.params().endpoints) {
        return Completion::stall();
    }
    let global_nak = state.dev.dctl & DCTL_GONSTS != 0;
    let (ctl, tsiz) = {
        let ep = &state.dev.dout[index];
        (ep.ctl, ep.tsiz)
    };
    if ctl & EPCTL_STALL != 0 {
        return Completion::stall();
    }
    if ctl & EPCTL_EPENA == 0 {
        if !src.is_empty() {
            state.dev.dout[index].int |= DOEPINT_OTEPDIS;
        }
        return Completion::nak();
    }
    if global_nak || ctl & EPCTL_NAKSTS != 0 {
        return Completion::nak();
    }
    let packets = pktcnt(index, false, tsiz);
    if packets == 0 {
        return Completion::nak();
    }
    if core.device_dma(state) && !state.rx.queue.is_empty() {
        // The bus master has not emptied the receive FIFO — a `SETUP` is
        // waiting there for its endpoint to be enabled — and this packet
        // would land behind it. A device that cannot take a packet yet NAKs
        // it; see the module docs.
        return Completion::nak();
    }

    let depth = core.rx_depth(state);
    let need = 1 + words_of(src.len()) + 1;
    if state.rx.words().saturating_add(need) > depth {
        // No room. A device whose receive FIFO is full NAKs, which is the whole
        // reason `NAK` exists (USB 2.0 §8.4.5).
        return Completion::nak();
    }

    let mps = packet_size(index, ctl);
    let remaining = xfrsiz(index, tsiz);
    let frame = state.dev.fnsof & 0xf;
    let taken = src.len().min(remaining as usize);
    if taken > 0 {
        state.rx.queue.push_back(RxPacket {
            status: (index as u32)
                | ((taken as u32) << RXSTS_BCNT_SHIFT)
                | (DPID_DATA0 << RXSTS_DPID_SHIFT)
                | (PKTSTS_OUT_DATA << RXSTS_PKTSTS_SHIFT)
                | (frame << RXSTS_FRMNUM_SHIFT),
            data: src[..taken].to_vec(),
        });
    }

    let short = (taken as u32) < mps;
    let ep = &mut state.dev.dout[index];
    let left = remaining.saturating_sub(taken as u32);
    let packets = packets.saturating_sub(1);
    ep.tsiz = set_counts(index, false, ep.tsiz, left, packets);
    // §5.8.3: a short packet ends the transfer whether or not the count ran
    // out, which is how a host tells a device it has finished.
    if packets == 0 || short {
        // The endpoint stops taking packets now; `XFRC` follows the
        // "transfer completed" word out of the FIFO ([`status_popped`]).
        ep.ctl &= !EPCTL_EPENA;
        state.rx.queue.push_back(RxPacket {
            status: (index as u32)
                | (DPID_DATA0 << RXSTS_DPID_SHIFT)
                | (PKTSTS_OUT_COMPLETE << RXSTS_PKTSTS_SHIFT)
                | (frame << RXSTS_FRMNUM_SHIFT),
            data: Vec::new(),
        });
    }
    Completion::ack(taken as u64)
}

// ---------------------------------------------------------------------------
// Buffer DMA: the bus master emptying the receive FIFO
// ---------------------------------------------------------------------------

/// Whether a register write at `offset` can let a waiting `SETUP` out of the
/// receive FIFO: a `DOEPCTLn` (which may set `EPENA`), or `GAHBCFG` (which may
/// set `DMAEN`). Anything else cannot, and costs no second look.
pub(super) fn may_release_dma(offset: u64) -> bool {
    offset == GAHBCFG
        || ((DOEP_BASE..super::DEVICE_END).contains(&offset)
            && (offset - DOEP_BASE).is_multiple_of(EP_STRIDE))
}

/// What the bus master does with the receive FIFO in device buffer-DMA mode:
/// write every packet at the head of it to its endpoint's `DOEPDMAn`, and
/// raise what the entries behind the data announce — `STUP` for a setup stage
/// done, `XFRC` for a transfer completed — exactly where an application's
/// `GRXSTSP` pop raises them in slave mode ([`status_popped`]).
///
/// Stops at a `SETUP` whose endpoint is not enabled (RM0433 §57.15.6: "it
/// does not write to the memory until EP0 is enabled"), and does nothing at
/// all in slave mode. The memory is written with no register lock held; each
/// pass takes one entry off the queue, so the loop ends with it.
pub(super) fn drain(core: &Dwc2) {
    loop {
        let (index, addr, data) = {
            let mut state = core.state.lock();
            if !core.device_dma(&state) {
                return;
            }
            let Some(head) = state.rx.queue.front() else {
                return;
            };
            let status = head.status;
            let index = (status & 0xf) as usize;
            let kind = (status >> RXSTS_PKTSTS_SHIFT) & 0xf;
            let enabled = state.dev.dout[index].ctl & EPCTL_EPENA != 0;
            if kind == PKTSTS_SETUP_DATA && !enabled {
                return;
            }
            let Some(packet) = state.rx.queue.pop_front() else {
                return;
            };
            match kind {
                PKTSTS_SETUP_DATA | PKTSTS_OUT_DATA => {
                    let ep = &mut state.dev.dout[index];
                    let addr = ep.dma;
                    ep.dma = ep.dma.wrapping_add(packet.data.len() as u32);
                    (index, addr, packet.data)
                }
                PKTSTS_SETUP_COMPLETE => {
                    status_popped(&mut state, status);
                    // "6. The core clears the endpoint enable bit for control
                    // OUT endpoints" (RM0433 §57.15.6, the setup stage's
                    // internal data flow).
                    state.dev.dout[index].ctl &= !EPCTL_EPENA;
                    continue;
                }
                _ => {
                    status_popped(&mut state, status);
                    continue;
                }
            }
        };
        if !core.dma.write(addr, &data) {
            let mut state = core.state.lock();
            state.dev.dout[index].int |= DOEPINT_AHBERR;
        }
    }
}

/// Serialize every endpoint's `DIEPDMAn` and `DOEPDMAn` when the variant has
/// them (`present`), and an empty sequence when it does not.
///
/// # Errors
///
/// Whatever the sink refuses.
pub(super) fn save_dma<S: Sink + ?Sized>(
    dev: &DeviceState,
    present: bool,
    w: &mut S,
) -> Result<()> {
    if !present {
        return w.write_seq_len(0);
    }
    w.write_seq_len(2 * MAX_ENDPOINTS as u64)?;
    for ep in &dev.din {
        w.write_u32(ep.dma)?;
    }
    for ep in &dev.dout {
        w.write_u32(ep.dma)?;
    }
    Ok(())
}

/// Restore what [`save_dma`] wrote. An empty sequence — a variant without
/// device DMA, or a version 5 chunk upgraded — leaves every address zero.
///
/// # Errors
///
/// [`Error::State`] for a truncated chunk, or for addresses on a variant
/// that has none.
pub(super) fn load_dma<'a, S: Source<'a> + ?Sized>(
    dev: &mut DeviceState,
    present: bool,
    r: &mut S,
) -> Result<()> {
    let count = r.read_seq_len(4)?;
    if count == 0 {
        return Ok(());
    }
    if !present || count != 2 * MAX_ENDPOINTS as u64 {
        return Err(Error::State(alloc::format!(
            "usb.dwc2: a snapshot with {count} device DMA addresses, not {}",
            if present { 2 * MAX_ENDPOINTS } else { 0 }
        )));
    }
    for ep in &mut dev.din {
        ep.dma = r.read_u32()?;
    }
    for ep in &mut dev.dout {
        ep.dma = r.read_u32()?;
    }
    Ok(())
}

/// How many due ticks [`save_pending`] writes when anything is pending: the
/// two global NAKs, each `IN` endpoint's `INEPNE` and disable, each `OUT`
/// endpoint's disable.
const PENDING_TICKS: u64 = 2 + 3 * MAX_ENDPOINTS as u64;

/// How a due tick that is not set is spelled in [`save_pending`]'s sequence.
const NOT_PENDING: u64 = u64::MAX;

/// Serialize the device half's delayed effects (version 7): an empty
/// sequence when nothing is on its way — what a version 6 chunk upgrades
/// to — and every due tick otherwise. A disable waiting for global `OUT` NAK
/// has no tick; its `EPDIS` is in `DOEPCTLn`, saved with the registers.
///
/// # Errors
///
/// Whatever the sink refuses.
pub(super) fn save_pending<S: Sink + ?Sized>(dev: &DeviceState, w: &mut S) -> Result<()> {
    let ticks: Vec<Option<u64>> = [dev.ginak_at, dev.gonak_at]
        .into_iter()
        .chain(dev.din.iter().flat_map(|ep| [ep.nak_at, ep.dis_at]))
        .chain(dev.dout.iter().map(|ep| ep.dis_at))
        .collect();
    if ticks.iter().all(Option::is_none) {
        return w.write_seq_len(0);
    }
    w.write_seq_len(PENDING_TICKS)?;
    for at in ticks {
        w.write_u64(at.unwrap_or(NOT_PENDING))?;
    }
    Ok(())
}

/// Restore what [`save_pending`] wrote.
///
/// # Errors
///
/// [`Error::State`] for a truncated chunk or a sequence of the wrong length.
pub(super) fn load_pending<'a, S: Source<'a> + ?Sized>(
    dev: &mut DeviceState,
    r: &mut S,
) -> Result<()> {
    let count = r.read_seq_len(8)?;
    if count == 0 {
        return Ok(());
    }
    if count != PENDING_TICKS {
        return Err(Error::State(alloc::format!(
            "usb.dwc2: a snapshot with {count} pending device effects, not {PENDING_TICKS}"
        )));
    }
    let mut next = || -> Result<Option<u64>> {
        let at = r.read_u64()?;
        Ok((at != NOT_PENDING).then_some(at))
    };
    dev.ginak_at = next()?;
    dev.gonak_at = next()?;
    for ep in &mut dev.din {
        ep.nak_at = next()?;
        ep.dis_at = next()?;
    }
    for ep in &mut dev.dout {
        ep.dis_at = next()?;
    }
    Ok(())
}
