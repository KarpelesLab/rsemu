//! rsemu's own C library: the ABI over the whole build's catalog.
//!
//! The ABI asks the library it is linked into for its catalog and its build
//! description (`rsemu-ffi`'s `provider` module has the contract). This is the
//! umbrella's answer — every family this build enabled
//! ([`catalog::compose`](crate::machine::catalog::compose)) and the umbrella's
//! [`build_info`](crate::build_info) — and is the only file of the C ABI that
//! names either. An embedder exporting the ABI over fewer families writes its
//! own two functions instead.

use alloc::string::String;
use std::sync::OnceLock;

use crate::machine::Catalog;

/// The composed catalog, for the life of the process: a catalog is a fact
/// about the build, so composing it once is enough, and composing it on every
/// `rsemu_catalog_count` would be a lot of work to learn the same number.
static CATALOG: OnceLock<Catalog> = OnceLock::new();

/// The whole build's catalog, composed on first use. A composition that fails
/// — a bug in a family's `register` — is reported on every call rather than
/// cached.
#[unsafe(no_mangle)]
fn __rsemu_ffi_catalog() -> crate::Result<&'static Catalog> {
    if let Some(catalog) = CATALOG.get() {
        return Ok(catalog);
    }
    let catalog = crate::machine::catalog::compose()?;
    Ok(CATALOG.get_or_init(|| catalog))
}

/// The umbrella's build description: the version and the enabled features.
#[unsafe(no_mangle)]
fn __rsemu_ffi_build_info() -> String {
    crate::build_info()
}
