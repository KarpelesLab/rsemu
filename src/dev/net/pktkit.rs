//! `pktkit` behind the [`NetLink`] seam: a hub, a TAP, slirp or a tunnel as
//! something a NIC model can be attached to.
//!
//! This is the one file under `dev/` that needs `std`, and it is the reason
//! `ROADMAP.md` §0 grants `dev/net/*` a `std` exception at all: `pktkit` is a
//! `std` crate. Everything else here — the seam, the NE2000 — is
//! `no_std + alloc`.
//!
//! # The bridge is a station, not a wrapper
//!
//! [`PktkitLink`] implements **both** traits. To `pktkit` it is an ordinary
//! `L2Device` — the emulated machine as a station on the network, which is what
//! it actually is — and to a NIC model it is a [`NetLink`]. So it plugs into an
//! `L2Hub`, a `connect_l2` cable, an `L2Adapter` in front of slirp or a
//! WireGuard tunnel, with nothing to configure:
//!
//! ```text
//!    the NIC model                PktkitLink                   pktkit
//!    ─────────────                ──────────                   ──────
//!    NetLink::transmit  ──────►  the installed L2Handler  ──►  hub / tap / slirp
//!                                                                    │
//!    NetLink::receive   ◄──────  NetPort (tick, seq queue) ◄──  L2Device::send
//!      (at a tick the                                            (a host thread)
//!       scheduler chose)
//! ```
//!
//! Wrapping somebody else's `L2Device` instead would not have worked, and the
//! reason is worth recording: `L2Hub::connect` installs a handler of its own on
//! every device it takes, so a wrapper that also called `set_handler` would
//! silently displace the hub and the station would go deaf.
//!
//! # Where push becomes pull
//!
//! `L2Device::send` is called the moment a frame exists, on whatever host
//! thread produced it, and at that instant the machine has no position in
//! virtual time. A NIC cannot accept a frame there: it would land in the
//! guest's receive ring on a different guest cycle on every run — the exact
//! non-determinism `CLAUDE.md` forbids. So the frame goes into a [`NetPort`]
//! and the NIC takes it out at a tick the scheduler chose.
//!
//! The queue publishes its earliest arrival into an atomic, which is what the
//! NIC answers `Device::next_event_tick` out of — it may not take a lock there.
//! A frame that lands between the scheduler asking that question and acting on
//! the answer therefore waits until the next time it asks, which is the next
//! quantum boundary. That is a bounded delay, not a stall, and it is far inside
//! the jitter a live host backend already has.
//!
//! # The determinism this does and does not buy
//!
//! A live backend is **not** deterministic and this bridge does not pretend
//! otherwise: which tick a frame lands on depends on when the host produced it.
//! What makes a run reproducible *afterwards* is
//! [`core::record`](crate::core::record), which this port is a channel of:
//! register it with [`ports::channel`](super::link::ports::channel) and
//! [`ports::sink`](super::link::ports::sink), and every frame is logged against
//! the scheduling-round boundary the machine delivered it on rather than
//! against a tick a host thread happened to produce. A station wired straight
//! to a hub — [`PktkitLink::inbox`] fed by `pktkit`'s own handler — is the
//! *unrecorded* form of the same path: the frames reach the guest, and nothing
//! writes down when.
//!
//! Two things in `pktkit` read the host's wall clock and are worth knowing
//! about before wiring a machine to them: `L2Hub`'s MAC-learning table ages
//! entries on `Instant::now`, and `L2Adapter`'s ARP and NDP caches expire the
//! same way. Neither is reachable from inside the scheduler and neither changes
//! what the guest sees on a two-station link, but a topology that depends on an
//! aged-out MAC entry is a topology whose *recording* is the only reproducible
//! artefact.
//!
//! # Threads
//!
//! This module spawns none and joins none. Backends that do — `pktkit`'s TAP
//! reader, its QEMU-socket server — spawn them on the host side of
//! [`L2Device::send`], which is above the `std` line and outside the scheduler
//! entirely. Nothing under `dev/` names `std::thread` (`CLAUDE.md`).

use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use pktkit::{Frame, L2Device, L2Handler};

use crate::core::sync::{LockRank, Mutex};

use super::link::{MacAddr, NetLink, NetPort};

/// The emulated machine as a station on a `pktkit` network.
///
/// An `L2Device` to `pktkit` and a [`NetLink`] to a NIC model. Hold it as an
/// `Arc`: `pktkit` has a blanket `L2Device` impl for `Arc<T>`, so the same
/// handle goes to `L2Hub::connect_arc`, to `connect_l2`, and to
/// [`Ne2000::with_link`](super::ne2000::Ne2000::with_link).
pub struct PktkitLink {
    /// Where arrivals wait for the machine to come and get them.
    inbox: Arc<NetPort>,
    /// What to call to put a frame on the network. Installed by whatever this
    /// station is attached to; `None` until then, which is a station with no
    /// cable in it.
    handler: Mutex<Option<L2Handler>>,
}

impl fmt::Debug for PktkitLink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PktkitLink")
            .field("mac", &self.inbox.mac())
            .field("attached", &self.handler.lock().is_some())
            .field("inbox", &self.inbox)
            .finish()
    }
}

impl PktkitLink {
    /// A station with a fresh inbox.
    #[must_use]
    pub fn new() -> Arc<PktkitLink> {
        PktkitLink::with_inbox(Arc::new(NetPort::new()))
    }

    /// A station whose inbox the caller already holds — a
    /// [`ports`](super::link::ports) entry a machine file named, or a port a
    /// test wants to record from.
    #[must_use]
    pub fn with_inbox(inbox: Arc<NetPort>) -> Arc<PktkitLink> {
        Arc::new(PktkitLink {
            inbox,
            // A leaf: the handler is cloned out from under this lock before it
            // is called, so nothing is ever held across the outward call.
            handler: Mutex::with_rank(LockRank::LEAF, None),
        })
    }

    /// The inbox arrivals are queued in.
    ///
    /// The host object a recording names: hand it to
    /// [`ports::sink`](super::link::ports::sink) and the frames it hands the
    /// guest become one stream of a recording.
    #[must_use]
    pub fn inbox(&self) -> &Arc<NetPort> {
        &self.inbox
    }

    /// Whether anything is on the other end of the cable yet.
    #[must_use]
    pub fn attached(&self) -> bool {
        self.handler.lock().is_some()
    }
}

impl L2Device for PktkitLink {
    fn set_handler(&self, h: L2Handler) {
        *self.handler.lock() = Some(h);
    }

    fn send(&self, frame: &Frame) -> pktkit::Result<()> {
        // The network handing the machine a frame. This is the push, and this
        // is where it stops: the bytes are copied into the inbox against "the
        // NIC's next look", and the NIC decides when that is.
        self.inbox.deliver(frame.as_bytes());
        Ok(())
    }

    fn hw_addr(&self) -> pktkit::MacAddr {
        pktkit::MacAddr(self.inbox.mac().octets())
    }

    fn close(&self) -> pktkit::Result<()> {
        *self.handler.lock() = None;
        // A station whose cable has been pulled has no carrier, and a driver
        // that transmits into it gets the data sheet's lost-carrier abort.
        self.inbox.set_link(false);
        Ok(())
    }
}

impl NetLink for PktkitLink {
    fn transmit(&self, _now: u64, frame: &[u8]) {
        // A frame the guest built can be anything, and `Frame::from_slice` is a
        // cast rather than a parse — a short one would only be rejected further
        // along, inside somebody else's accessor. Refuse it here.
        if frame.len() < 14 {
            return;
        }
        // Cloned out from under the lock, then called with nothing held: a hub
        // calls straight into a peer device from inside this (`CLAUDE.md`,
        // re-entrancy).
        let handler = self.handler.lock().clone();
        if let Some(handler) = handler {
            // Errors are the wire's, not the guest's: a real NIC transmitting
            // into a dead cable also reports success to its driver.
            let _ = handler(Frame::from_slice(frame));
        }
    }

    fn receive(&self, now: u64) -> Option<Vec<u8>> {
        self.inbox.receive(now)
    }

    fn next_arrival(&self) -> Option<u64> {
        self.inbox.next_arrival()
    }

    fn link_up(&self) -> bool {
        self.inbox.link_up()
    }

    fn set_mac(&self, mac: MacAddr) {
        self.inbox.set_mac(mac);
    }
}

impl From<MacAddr> for pktkit::MacAddr {
    fn from(mac: MacAddr) -> pktkit::MacAddr {
        pktkit::MacAddr(mac.octets())
    }
}

/// The seam's address type from `pktkit`'s.
///
/// A function rather than the other `From` impl, because the orphan rule allows
/// exactly one of the two to be written here.
#[must_use]
pub fn from_pktkit_mac(mac: pktkit::MacAddr) -> MacAddr {
    MacAddr::new(mac.0)
}

#[cfg(test)]
mod tests;
