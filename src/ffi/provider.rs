//! What the C ABI is built over: a [`Catalog`] and a build description, both
//! supplied by the library that links this module in (`docs/split/design.md`
//! §2.3 and §7 Q10).
//!
//! The ABI has to answer "which machines does this library ship?" and "what
//! is in this build?", and neither answer is this module's: a library over the
//! whole tree ships every family, and one an embedder built over the K210
//! family alone ships the K210 boards. So the ABI names no family and no
//! board. It asks for a catalog through two Rust-ABI symbols the final library
//! defines — the way a `#[global_allocator]` or `getrandom`'s custom backend
//! is supplied — and every entry point reads that catalog: its boards, its
//! registry, its build options, its built-in images and its generated
//! firmware.
//!
//! ```ignore
//! #[unsafe(no_mangle)]
//! fn __rsemu_ffi_catalog() -> rsemu::Result<&'static Catalog> {
//!     static CATALOG: OnceLock<Catalog> = OnceLock::new();
//!     // compose once, then hand out the same catalog for the process
//! }
//!
//! #[unsafe(no_mangle)]
//! fn __rsemu_ffi_build_info() -> String {
//!     // what `rsemu_build_info` reports
//! }
//! ```
//!
//! rsemu's own build defines them in `ffi::compose`, over the full
//! composition. A library that links this module and defines neither fails
//! to link, naming the missing symbol, which is the right time to find out.
//! They are Rust functions, not C ones: C cannot call them, and they are not
//! part of `include/rsemu.h`.

use alloc::string::String;

use crate::machine::Catalog;

// SAFETY: both symbols are defined exactly once, by the library this module is
// linked into, with exactly these Rust signatures (rsemu's own definitions are
// in `ffi::compose`; the module docs give the contract to anyone else). Rust
// ABI to Rust ABI within one compilation's link, so the types match by
// construction of the definitions, and neither has a precondition — hence
// `safe fn`.
unsafe extern "Rust" {
    safe fn __rsemu_ffi_catalog() -> crate::Result<&'static Catalog>;
    safe fn __rsemu_ffi_build_info() -> String;
}

/// The catalog the ABI serves.
pub(super) fn catalog() -> crate::Result<&'static Catalog> {
    __rsemu_ffi_catalog()
}

/// What `rsemu_build_info` reports.
pub(super) fn build_info() -> String {
    __rsemu_ffi_build_info()
}
