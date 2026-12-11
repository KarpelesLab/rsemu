//! The C ABI, which is the `rsemu-ffi` crate now, and the provider that
//! instantiates it over this build's catalog.
//!
//! Every entry point is re-exported from [`rsemu_ffi`]; change them in the
//! `rsemu-ffi` repository (`docs/split/design.md` §16.5). What stays here is
//! `compose`, the two functions the ABI asks the library it is linked into for
//! (its catalog and its build description), answered with every family this
//! build composes.
// `compose` defines the provider symbols with `#[unsafe(no_mangle)]`.
#![allow(unsafe_code)]

mod compose;

pub use rsemu_ffi::*;
