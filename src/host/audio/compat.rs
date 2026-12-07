//! The sound chip adapters under their old `host::audio` names.
//!
//! Each adapter lives with its device family now (`dev::apu::audio`,
//! `dev::gb::audio`, …) and registers an [`AudioHook`](super::AudioHook) in
//! the catalog; a frontend iterates the hooks. This module is what keeps
//! today's spellings working on top of that, and it is the umbrella's
//! (`docs/split/design.md` §2.3, §8.3): naming every family at once is what a
//! composition does, and what a seam must not.

#[cfg(feature = "dev-amiga")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-amiga")))]
pub use crate::dev::amiga::audio as amiga;

#[cfg(feature = "dev-gb")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-gb")))]
pub use crate::dev::gb::audio as gb;

#[cfg(feature = "dev-mac")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-mac")))]
pub use crate::dev::mac::audio as mac;

#[cfg(feature = "dev-nes")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-nes")))]
pub use crate::dev::apu::audio as nes;

#[cfg(feature = "dev-sms")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-sms")))]
pub use crate::dev::sms::audio as sms;

#[cfg(feature = "dev-snes")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-snes")))]
pub use crate::dev::snes::audio as snes;
