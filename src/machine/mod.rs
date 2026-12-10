//! The machine-description language and the running machine, from
//! `rsemu-core`, plus the two parts that stay with the CLI: the catalog of
//! every family this build composes ([`catalog`]) and the snapshot
//! migrations they register ([`migrate`]).
//!
//! The rest is re-exported from [`rsemu_core::machine`]; change it in the
//! `rsemu-core` repository (`docs/split/design.md` §16.5).

pub use rsemu_core::machine::*;

pub mod catalog;
pub mod migrate;

pub use crate::machine::migrate::default_migrations;
