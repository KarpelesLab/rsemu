//! The console pads and the USB mouse under their old `host::input` names.
//!
//! The input seam itself ([`PadPort`], [`PadHook`], [`PadPortSink`]) has no
//! device in it; each console implements [`PadPort`] on its own pad port and
//! carries its own translation from the host's [`buttons`] mask, and the HID
//! mouse's sink lives with the mouse (`dev::usb::hid::pointer`). This module is
//! what keeps today's spellings working on top of that: an enum over every
//! console this build has, and a sink over it. It is the umbrella's
//! (`docs/split/design.md` §2.3, §8.3): naming every console at once is what a
//! composition does, and what a seam must not.

#[cfg(any(
    feature = "dev-nes",
    feature = "dev-gb",
    feature = "dev-sms",
    feature = "dev-snes"
))]
use {
    super::{InputEvent, InputSink, PadPort, button, buttons},
    alloc::sync::Arc,
    core::sync::atomic::{AtomicU16, Ordering},
};

#[cfg(feature = "dev-usb-hid")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-usb-hid")))]
pub use crate::dev::usb::hid::pointer::MouseSink;

use super::PadHook;

/// The interception that gets a host an `Arc<HidMouse>` out of a described
/// machine, at its old path; it lives with the mouse now.
#[cfg(feature = "dev-usb-hid")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-usb-hid")))]
pub mod mouse {
    pub use crate::dev::usb::hid::pointer::capture;
}

// The other input adapters, which live with their families and register an
// `InputHook` each, at their old `host::input::<name>` paths.

#[cfg(feature = "dev-amiga")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-amiga")))]
pub use crate::dev::amiga::input as amiga;

#[cfg(feature = "dev-mac")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-mac")))]
pub use crate::dev::mac::input as mac;

#[cfg(feature = "dev-navi")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-navi")))]
pub use crate::dev::navi::input as navi;

#[cfg(any(
    feature = "dev-bu21023",
    feature = "dev-ft6x06",
    feature = "dev-gt911",
    feature = "dev-cst3xx"
))]
#[cfg_attr(
    docsrs,
    doc(cfg(any(
        feature = "dev-bu21023",
        feature = "dev-ft6x06",
        feature = "dev-gt911",
        feature = "dev-cst3xx"
    )))
)]
pub use crate::dev::periph::touch;

#[cfg(any(feature = "dev-keypad-matrix", feature = "dev-stm32-tsc"))]
#[cfg_attr(
    docsrs,
    doc(cfg(any(feature = "dev-keypad-matrix", feature = "dev-stm32-tsc")))
)]
pub use crate::dev::periph::keys as keypad;

#[cfg(feature = "dev-stm32-tsc")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stm32-tsc")))]
pub use crate::dev::stm32::tsc::keys as tsc;

/// Every console pad this build has, as hooks, in the order [`Pads::take`]
/// asks them.
pub const PAD_HOOKS: &[PadHook] = &[
    #[cfg(feature = "dev-nes")]
    crate::dev::nes::input::pads::HOOK,
    #[cfg(feature = "dev-gb")]
    crate::dev::gb::joypad::pads::HOOK,
    #[cfg(feature = "dev-sms")]
    crate::dev::sms::io::pads::HOOK,
    #[cfg(feature = "dev-snes")]
    crate::dev::snes::input::pads::HOOK,
];

/// Whichever console's controllers this machine has, behind one host mask.
///
/// Translating [`buttons`] onto a console's own pins is each console's
/// [`PadPort`] implementation; this enum only says which one, and it is what
/// `wasm::rsemu_set_buttons` drives. A frontend that does not need the
/// concrete type takes an `Arc<dyn PadPort>` from the catalog's pad hooks
/// instead ([`take_pad`](super::take_pad)).
///
/// A build with no controller device at all has no variants here, which is why
/// every use of it carries the same `any(...)` gate.
#[cfg(any(
    feature = "dev-nes",
    feature = "dev-gb",
    feature = "dev-sms",
    feature = "dev-snes"
))]
#[cfg_attr(
    docsrs,
    doc(cfg(any(
        feature = "dev-nes",
        feature = "dev-gb",
        feature = "dev-sms",
        feature = "dev-snes"
    )))
)]
#[derive(Debug, Clone)]
pub enum Pads {
    /// Two NES ports, in the shift register's own order — no translation.
    #[cfg(feature = "dev-nes")]
    Nes(Arc<crate::dev::nes::input::Pad>),
    /// The Game Boy's one matrix.
    #[cfg(feature = "dev-gb")]
    Gb(Arc<crate::dev::gb::joypad::GbPad>),
    /// Two Master System ports, plus the console's own Pause button.
    #[cfg(feature = "dev-sms")]
    Sms(Arc<crate::dev::sms::io::SmsPads>),
    /// Two SNES ports: all twelve buttons, translated to the pad's own
    /// B-first order.
    #[cfg(feature = "dev-snes")]
    Snes(Arc<crate::dev::snes::input::Pad>),
}

#[cfg(any(
    feature = "dev-nes",
    feature = "dev-gb",
    feature = "dev-sms",
    feature = "dev-snes"
))]
impl Pads {
    /// Apply the host mask for controller `port`.
    pub fn set(&self, port: usize, mask: u16) {
        match self {
            #[cfg(feature = "dev-nes")]
            Pads::Nes(pad) => PadPort::set(&**pad, port, mask),
            #[cfg(feature = "dev-gb")]
            Pads::Gb(pad) => PadPort::set(&**pad, port, mask),
            #[cfg(feature = "dev-sms")]
            Pads::Sms(pads) => PadPort::set(&**pads, port, mask),
            #[cfg(feature = "dev-snes")]
            Pads::Snes(pad) => PadPort::set(&**pad, port, mask),
        }
    }

    /// The same pads as the seam sees them.
    #[must_use]
    pub fn port(&self) -> Arc<dyn PadPort> {
        match self {
            #[cfg(feature = "dev-nes")]
            Pads::Nes(pad) => Arc::clone(pad) as Arc<dyn PadPort>,
            #[cfg(feature = "dev-gb")]
            Pads::Gb(pad) => Arc::clone(pad) as Arc<dyn PadPort>,
            #[cfg(feature = "dev-sms")]
            Pads::Sms(pads) => Arc::clone(pads) as Arc<dyn PadPort>,
            #[cfg(feature = "dev-snes")]
            Pads::Snes(pad) => Arc::clone(pad) as Arc<dyn PadPort>,
        }
    }

    /// Whatever this build's machine opened, found by name in `hosts`.
    ///
    /// The same name-based seam each console uses, and the **only** input door:
    /// each family's `pads` module is what a recorder registers as a channel, so
    /// a button pressed through this is a button a replay reproduces.
    ///
    /// All four families file their port under the same
    /// [`HostKind`](crate::core::hosts::HostKind) — `pad`. So listing that kind
    /// and hoping a NES-typed `get` succeeds is exactly the defect this
    /// function exists to remove — the downcast fails for a Game Boy, quietly,
    /// and the guest never sees a button. Each family is asked for *its own*
    /// type instead, and the first that answers wins: no machine has two
    /// consoles' controllers on it.
    #[must_use]
    pub fn take(hosts: &crate::core::hosts::HostObjects) -> Option<Pads> {
        #[cfg(feature = "dev-nes")]
        if let Some(pad) = crate::dev::nes::input::pads::find(hosts) {
            return Some(Pads::Nes(pad));
        }
        #[cfg(feature = "dev-gb")]
        if let Some(pad) = crate::dev::gb::joypad::pads::find(hosts) {
            return Some(Pads::Gb(pad));
        }
        #[cfg(feature = "dev-sms")]
        if let Some(pads) = crate::dev::sms::io::pads::find(hosts) {
            return Some(Pads::Sms(pads));
        }
        #[cfg(feature = "dev-snes")]
        if let Some(pad) = crate::dev::snes::input::pads::find(hosts) {
            return Some(Pads::Snes(pad));
        }
        None
    }
}

/// An [`InputSink`] that holds buttons down on a console's controller.
///
/// Level rather than edge: a pad is a latch the console samples, so what the
/// sink keeps is the held mask, and the guest reads whatever is set when it
/// strobes. The same sink as [`PadPortSink`](super::PadPortSink), keeping the
/// concrete [`Pads`] it was opened over.
#[cfg(any(
    feature = "dev-nes",
    feature = "dev-gb",
    feature = "dev-sms",
    feature = "dev-snes"
))]
#[cfg_attr(
    docsrs,
    doc(cfg(any(
        feature = "dev-nes",
        feature = "dev-gb",
        feature = "dev-sms",
        feature = "dev-snes"
    )))
)]
#[derive(Debug)]
pub struct PadSink {
    pads: Pads,
    port: usize,
    held: AtomicU16,
}

#[cfg(any(
    feature = "dev-nes",
    feature = "dev-gb",
    feature = "dev-sms",
    feature = "dev-snes"
))]
impl PadSink {
    /// Drive controller `port` of `pads`.
    #[must_use]
    pub fn new(pads: Pads, port: usize) -> PadSink {
        PadSink {
            pads,
            port,
            held: AtomicU16::new(buttons::NONE),
        }
    }

    /// Drive controller `port` of whatever this build's machine opened.
    ///
    /// `None` for a machine with no controllers — a serial console, a bare
    /// display panel — which is not an error and must not be reported as one.
    #[must_use]
    pub fn open(hosts: &crate::core::hosts::HostObjects, port: usize) -> Option<PadSink> {
        Pads::take(hosts).map(|pads| PadSink::new(pads, port))
    }

    /// Which buttons this sink is holding.
    #[must_use]
    pub fn held(&self) -> u16 {
        self.held.load(Ordering::Relaxed)
    }
}

#[cfg(any(
    feature = "dev-nes",
    feature = "dev-gb",
    feature = "dev-sms",
    feature = "dev-snes"
))]
impl InputSink for PadSink {
    fn deliver(&self, event: InputEvent) {
        let InputEvent::Key { keysym, down } = event else {
            return;
        };
        let Some(bit) = button(keysym) else {
            return;
        };
        let previous = self.held.load(Ordering::Relaxed);
        let next = if down {
            previous | bit
        } else {
            previous & !bit
        };
        self.held.store(next, Ordering::Relaxed);
        self.pads.set(self.port, next);
    }
}

#[cfg(test)]
mod tests;
