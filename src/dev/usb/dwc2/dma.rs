//! Buffer DMA: the host channels of a dwc2 core that masters the bus itself.
//!
//! The core this module serves is [`Variant::Bcm2835`]'s — the Raspberry Pi's
//! — synthesised with the internal DMA (`GHWCFG2.OTGARCH` = 2). With
//! `GAHBCFG.DMAEN` set the FIFO windows go quiet and each host channel gets a
//! fourth register, `HCDMAn` at `+0x14` in its block, holding the address its
//! data is fetched from (`OUT`, `SETUP`) or stored to (`IN`). Everything else
//! the driver programs is what slave mode programs: `HCCHARn`, `HCTSIZn` with
//! its byte count, packet count and data PID, `HCINTMSKn`.
//!
//! ```text
//!   guest                         this core                     fabric
//!   ─────                         ─────────                     ──────
//!   buffer in RAM  ◄── HCDMAn ──► the bus master
//!   HCTSIZn  = size|cnt|pid       every packet of the transfer ──► device
//!   HCCHARn  = …|CHENA       ─►   channel armed
//!   HCINTn   ◄──────────────────  XFRC|CHH, or the reason it stopped
//! ```
//!
//! # What changes from slave mode
//!
//! * **No FIFO traffic.** An `OUT` or `SETUP` packet is read from `HCDMAn`
//!   and an `IN` packet is written there; `GRXSTSP` announces nothing, so
//!   `GINTSTS.RXFLVL` stays clear and the transmit FIFOs always read empty.
//!   `HCDMAn` advances by every byte moved, which is how a driver can see how
//!   far a halted transfer got.
//! * **The channel halts itself when the transfer ends.** `XFRC` comes with
//!   `CHH`, and so does every other way a transfer can end — `STALL`,
//!   `XACTERR` (nothing answered), `BBLERR`, `AHBERR` (the bus master's own
//!   access faulted). A buffer-DMA driver unmasks `CHH` and reads the reason
//!   out of `HCINTn` when it fires.
//! * **A non-periodic `NAK` is retried by the core**, not reported as the end
//!   of anything: the bit is set and the channel stays armed, and the frame
//!   loop issues the token again while the frame has room. A **periodic**
//!   channel gets one try per frame, as its service interval says, and a
//!   `NAK` there halts it with `CHH`, which is how an interrupt endpoint with
//!   nothing to say is reported.
//!
//! Those three are the buffer-DMA host sequences of ST's **RM0090** (OTG_HS,
//! §35, the core's DMA mode, which the STM32F4's high-speed block shares with
//! the Raspberry Pi's — the same Synopsys IP), and the register and bit names
//! are FreeBSD's `dwc_otgreg.h` (BSD-2-Clause, © 2010, 2011 Aleksandr Rybalko),
//! which gives `HCDMA(ch)` at `0x514 + 32 * ch` and `HCINT_AHBERR` at bit 2.
//! No driver was read: Linux's `dwc_otg` and `dwc2` are GPL-2.0 and neither was
//! opened (`ROADMAP.md` §1).
//!
//! # Not modelled
//!
//! Descriptor DMA (`HCFG.DESCDMA` with a frame list), split transactions
//! through a hub's transaction translator (`HCSPLTn` still stores and reads
//! back), and the BCM2835 device half's DMA: in device mode that core's
//! windows carry the data whatever `DMAEN` says. (The device-half buffer DMA
//! the H7 and the ESP32-S3 variants have is in [`super::device`], and masters
//! the bus through the same port.)
//!
//! # Lock order
//!
//! The bus master's accesses are made with **no register lock held**, as
//! every other outward call of this core is: the decision is made under the
//! lock, the lock is released, the memory is read or written, and the result
//! is folded back in under the lock again. A guest that reprograms a channel
//! in that gap gets a strange transfer, never a panic — every count moves by
//! saturating arithmetic.

use alloc::sync::{Arc, Weak};
use alloc::vec;

use core::fmt;

use super::{
    DPID_DATA1, DPID_SETUP, Dwc2, HCINT_ACK, HCINT_BBERR, HCINT_NAK, HCINT_STALL, HCINT_TXERR,
    HCINT_XFRC, Job, JobKind, next_dpid,
};
use crate::bus::usb::{Completion, SetupPacket, Status, TransferType};
use crate::core::space::{AddressSpace, MemAttrs, RequesterId};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};

#[cfg(doc)]
use super::Variant;

/// `HCINTn.AHBERR`, bit 2: the bus master's own access failed (FreeBSD
/// `dwc_otgreg.h`, `HCINT_AHBERR`). Only buffer DMA raises it.
pub const HCINT_AHBERR: u32 = 1 << 2;

/// The space a dwc2 core's bus master reaches, once a board gives it one.
///
/// Held **weakly**: the machine owns the space, and a device that kept its own
/// space alive would close a cycle nothing could break.
pub(super) struct DmaPort {
    space: Mutex<Option<Weak<AddressSpace>>>,
    requester: AtomicU32,
}

impl fmt::Debug for DmaPort {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DmaPort")
            .field("bound", &self.space.lock().is_some())
            .finish_non_exhaustive()
    }
}

impl DmaPort {
    /// No space yet.
    pub(super) fn new() -> DmaPort {
        DmaPort {
            space: Mutex::with_rank(LockRank::WIRE, None),
            requester: AtomicU32::new(0),
        }
    }

    /// Give the bus master `space`, its accesses tagged as `requester`.
    pub(super) fn attach(&self, space: &Arc<AddressSpace>, requester: RequesterId) {
        *self.space.lock() = Some(Arc::downgrade(space));
        self.requester.store(requester.0, Ordering::Relaxed);
    }

    fn space(&self) -> Option<Arc<AddressSpace>> {
        self.space.lock().as_ref().and_then(Weak::upgrade)
    }

    fn attrs(&self) -> MemAttrs {
        MemAttrs::DEFAULT.with_requester(RequesterId(self.requester.load(Ordering::Relaxed)))
    }

    /// Read `dst.len()` bytes at `addr`. `false` for a fault, or for a board
    /// that gave the core no space to master.
    pub(super) fn read(&self, addr: u32, dst: &mut [u8]) -> bool {
        self.read_as(addr, dst, false)
    }

    /// [`DmaPort::read`], as a debugger's access when `debug` is set — what
    /// a side-effect-free peek at an `IN` endpoint reads its packet with.
    pub(super) fn read_as(&self, addr: u32, dst: &mut [u8], debug: bool) -> bool {
        if dst.is_empty() {
            return true;
        }
        let attrs = if debug { MemAttrs::DEBUG } else { self.attrs() };
        self.space()
            .is_some_and(|space| space.read_bytes(u64::from(addr), dst, attrs).is_ok())
    }

    /// Write `src` at `addr`. `false` as for [`DmaPort::read`].
    pub(super) fn write(&self, addr: u32, src: &[u8]) -> bool {
        if src.is_empty() {
            return true;
        }
        self.space().is_some_and(|space| {
            space
                .write_bytes(u64::from(addr), src, self.attrs())
                .is_ok()
        })
    }
}

/// What a buffer-DMA channel wants to do, decided under the lock; the data an
/// `OUT` or `SETUP` carries is fetched afterwards, without it.
enum Plan {
    In,
    Setup,
    Out(u32),
}

/// Decide channel `channel`'s next transaction, fetching its data.
///
/// `None` is "not this time": not armed, out of packets, already served this
/// frame — or halted here, by a malformed `SETUP` or a fault fetching it.
pub(super) fn prepare(core: &Dwc2, channel: usize, served: bool) -> Option<Job> {
    let (plan, mut job) = {
        let mut state = core.state.lock();
        let c = state.channels.get_mut(channel)?;
        if !c.armed() || c.pktcnt() == 0 {
            return None;
        }
        let periodic = c.periodic();
        if periodic && served {
            return None;
        }
        let mps = c.mps();
        let plan = if c.dir_in() {
            Plan::In
        } else if c.dpid() == DPID_SETUP && matches!(c.transfer_type(), TransferType::Control) {
            if c.xfrsiz() < SetupPacket::SIZE as u32 {
                // Eight bytes, always (USB 2.0 §9.3), as in slave mode.
                c.hcint |= HCINT_TXERR;
                c.halt();
                return None;
            }
            Plan::Setup
        } else {
            Plan::Out(mps.min(c.xfrsiz()))
        };
        let want = match plan {
            Plan::In => mps,
            Plan::Setup => SetupPacket::SIZE as u32,
            Plan::Out(n) => n,
        };
        (
            plan,
            Job {
                device: c.address(),
                endpoint: c.endpoint(),
                kind: JobKind::In,
                periodic,
                want,
                addr: c.hcdma,
            },
        )
    };

    match plan {
        Plan::In => {}
        Plan::Setup => {
            let mut raw = [0u8; SetupPacket::SIZE as usize];
            if !core.dma.read(job.addr, &mut raw) {
                fault(core, channel);
                return None;
            }
            job.kind = JobKind::Setup(SetupPacket::decode(&raw));
        }
        Plan::Out(n) => {
            let mut data = vec![0u8; n as usize];
            if !core.dma.read(job.addr, &mut data) {
                fault(core, channel);
                return None;
            }
            job.kind = JobKind::Out(data);
        }
    }
    Some(job)
}

/// Halt channel `channel` because the bus master's access faulted.
fn fault(core: &Dwc2, channel: usize) {
    let mut state = core.state.lock();
    if let Some(c) = state.channels.get_mut(channel) {
        c.hcint |= HCINT_AHBERR;
        c.halt();
    }
}

/// Fold one transaction's outcome back into a buffer-DMA channel, storing an
/// `IN` packet's bytes at `HCDMAn` first.
pub(super) fn retire(core: &Dwc2, channel: usize, job: &Job, completion: Completion, data: &[u8]) {
    let input = matches!(job.kind, JobKind::In);
    let mut stored = true;
    if completion.status == Status::Ack && input && !data.is_empty() {
        let room = {
            let state = core.state.lock();
            state.channels.get(channel).map_or(0, |c| c.xfrsiz())
        };
        // A packet bigger than what is left is babble, below, and is not
        // stored: the driver's buffer ends where `XFRSIZ` says it does.
        if data.len() as u32 <= room {
            stored = core.dma.write(job.addr, data);
        }
    }

    let mut state = core.state.lock();
    let Some(c) = state.channels.get_mut(channel) else {
        return;
    };
    if !stored {
        c.hcint |= HCINT_AHBERR;
        c.halt();
        return;
    }
    match completion.status {
        Status::Ack => {
            c.hcint |= HCINT_ACK;
            let moved = match &job.kind {
                JobKind::Setup(_) => SetupPacket::SIZE as u32,
                JobKind::Out(sent) => sent.len() as u32,
                JobKind::In => data.len() as u32,
            };
            if input && moved > c.xfrsiz() {
                // More than the driver said it would take (USB 2.0 §8.7.4).
                c.hcint |= HCINT_BBERR;
                c.halt();
                return;
            }
            c.set_xfrsiz(c.xfrsiz().saturating_sub(moved));
            c.set_pktcnt(c.pktcnt().saturating_sub(1));
            c.hcdma = c.hcdma.wrapping_add(moved);
            let dpid = c.dpid();
            c.set_dpid(match job.kind {
                // §8.6.1: whatever follows a `SETUP` is `DATA1`.
                JobKind::Setup(_) => DPID_DATA1,
                _ => next_dpid(dpid),
            });
            let short = input && moved < c.mps();
            if short || c.pktcnt() == 0 {
                c.hcint |= HCINT_XFRC;
                c.halt();
            }
        }
        Status::Nak => {
            c.hcint |= HCINT_NAK;
            if job.periodic {
                c.halt();
            }
        }
        Status::Stall => {
            c.hcint |= HCINT_STALL;
            c.halt();
        }
        Status::Babble => {
            c.hcint |= HCINT_BBERR;
            c.halt();
        }
        Status::NoDevice | Status::Error => {
            c.hcint |= HCINT_TXERR;
            c.halt();
        }
    }
}
