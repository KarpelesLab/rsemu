//! The host-facing layer: where rsemu meets the machine it is running *on*
//! (`ROADMAP.md` §3, §8).
//!
//! Everything below this module is `no_std + alloc` and knows nothing about
//! files, terminals, windows or wall clocks. This is the one place in the tree
//! — along with `jit/` and `accel/` — that is allowed to.
//!
//! | Module | Needs `std` | Covers |
//! | --- | --- | --- |
//! | [`chardev`] | no | the character-stream seam: a byte pipe a device model can hold |
//! | [`terminal`] | yes | that seam, driven by the process's own stdin and stdout |
//! | [`display`] | no | the scanout seam: a guest surface, converted to host pixels |
//! | [`audio`] | no | the audio seam: a guest's samples, converted and rate-matched |
//! | [`input`] | no | the input seam: keys and pointer, at a virtual instant |
//! | `media` | yes | where a media slot's bytes come from, when a file is not the whole answer |
//! | `nvram` | yes | battery saves kept in files between runs |
//! | `clock` | yes | the host's monotonic clock, which only the rate controller reads |
//! | [`signal`] | yes | `SIGINT`, `SIGTERM` and `SIGHUP`, turned into a flag a run loop reads |
//! | `listen` | yes | where a remote frontend binds, and the loopback-by-default rule |
//! | `gdb` | yes | the GDB remote serial protocol over TCP (§8) |
//! | `monitor` | yes | the console: a stopped machine, asked questions and steered (§8) |
//! | `vnc` | yes | the RFB protocol over TCP: a screen and a keyboard (§8) |
//! | `window` | yes | a native window through `minifb`, the one opt-in GUI dependency |
//!
//! # Why the trait is not itself `std`
//!
//! A device model has to *hold* the far end of a character stream — the Apple 1
//! PIA does, and a 16550 will — and device models are `no_std`. So
//! [`chardev`] is `core + alloc` and always compiles, and only the backends
//! that actually touch the operating system ([`terminal`]) are behind `std`.
//! A `no_std` build gets the trait and the in-memory port, which is exactly
//! what a deterministic test or a wasm embedder wants.

// The seams themselves are `rsemu-core`'s (`docs/split/design.md` §1.2);
// `audio`, `display` and `input` add the adapters under their old paths.
pub mod audio;
pub use rsemu_core::host::chardev;
pub mod display;
pub mod input;

#[cfg(feature = "std")]
#[cfg_attr(docsrs, doc(cfg(feature = "std")))]
pub use rsemu_core::host::clock;

#[cfg(feature = "std")]
#[cfg_attr(docsrs, doc(cfg(feature = "std")))]
pub use rsemu_host::listen;

#[cfg(feature = "std")]
#[cfg_attr(docsrs, doc(cfg(feature = "std")))]
pub use rsemu_host::media;

#[cfg(feature = "std")]
#[cfg_attr(docsrs, doc(cfg(feature = "std")))]
pub use rsemu_host::nvram;

#[cfg(feature = "std")]
#[cfg_attr(docsrs, doc(cfg(feature = "std")))]
pub use rsemu_core::host::signal;

#[cfg(feature = "std")]
#[cfg_attr(docsrs, doc(cfg(feature = "std")))]
pub use rsemu_host::terminal;

// Not feature-gated, unlike everything else optional in this tree. The module
// is what *answers* "can this build trace?", and a facility that disappears
// when it is off cannot say no — the command line would have to answer "unknown
// option" to `--trace`, which is the wrong sentence. The `trace` feature gates
// what the counters cost, not whether the question can be asked.
/// The trace frontend, from `rsemu-host`, with the per-CPU hook table this
/// build composes ([`trace::TRACE_HOOKS`], [`trace::install`]), which is not
/// part of it.
pub mod trace {
    pub use rsemu_host::trace::*;

    mod compat;
    pub use self::compat::{TRACE_HOOKS, install};
}

#[cfg(feature = "gdb")]
#[cfg_attr(docsrs, doc(cfg(feature = "gdb")))]
/// The gdb stub, from `rsemu-host`, with the register maps of this build's
/// cores ([`gdb::arch`]), which are not part of it.
pub mod gdb {
    pub use rsemu_host::gdb::*;

    pub mod arch;
}

#[cfg(feature = "monitor")]
#[cfg_attr(docsrs, doc(cfg(feature = "monitor")))]
pub use rsemu_host::monitor;

#[cfg(feature = "vnc")]
#[cfg_attr(docsrs, doc(cfg(feature = "vnc")))]
pub use rsemu_host::vnc;

#[cfg(feature = "window")]
#[cfg_attr(docsrs, doc(cfg(feature = "window")))]
pub use rsemu_host::window;
