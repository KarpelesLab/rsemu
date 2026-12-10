//! The input seam, from `rsemu-core`, with the console pads, the USB mouse
//! and the input adapters under their old names, which are not part of it.

pub use rsemu_core::host::input::*;

// The console pads, the USB mouse and the input adapters under their old
// names: the umbrella's compatibility surface over the families, not part of
// the seam.
mod compat;
pub use crate::host::input::compat::*;
