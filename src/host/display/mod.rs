//! The display seam, from `rsemu-core`, with the adapters under their old
//! paths, which are not part of it, and the PNG writer from `rsemu-host`.

pub use rsemu_core::host::display::*;

// The adapters under their old `host::display::<name>` paths: the umbrella's
// compatibility surface over the families, not part of the seam.
mod compat;
// Empty in a build with no display family, which is what the allow is for.
#[allow(unused_imports, unreachable_pub)]
pub use crate::host::display::compat::*;

#[cfg(feature = "display-png")]
#[cfg_attr(docsrs, doc(cfg(feature = "display-png")))]
pub use rsemu_host::display::png;
