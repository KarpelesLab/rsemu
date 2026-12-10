//! The audio seam, from `rsemu-core`, with the adapters under their old
//! paths, which are not part of it.

pub use rsemu_core::host::audio::*;

// The adapters under their old `host::audio::<name>` paths: the umbrella's
// compatibility surface over the families, not part of the seam.
mod compat;
// Empty in a build with no sound chip, which is what the allow is for.
#[allow(unused_imports, unreachable_pub)]
pub use crate::host::audio::compat::*;
