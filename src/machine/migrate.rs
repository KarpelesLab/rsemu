//! The snapshot upgrade table this build ships (`ROADMAP.md` §4.5).
//!
//! A class version with no migration step is decoration: bumping it orphans
//! every snapshot an earlier build wrote, cleanly and with a message naming the
//! gap, but orphaned all the same. [`core::state`](crate::core::state) has the
//! mechanism — [`Migrations`] and the `vN -> vN+1` chain — and this module is
//! where the steps are collected so that
//! [`Machine::load`](crate::machine::Machine::load) can run them without the
//! caller arranging anything. That matters because the load path with real
//! users on it is `rsemu_load` in `crate::wasm`, reached from a button in
//! `web/src/session.js`: nobody there is in a position to build a table.
//!
//! # Each family registers its own steps
//!
//! This used to be one flat list, on the argument that "which classes can
//! carry an old save state forward" should be answerable by opening one file.
//! A crate that ships one family's boards cannot carry a list naming every
//! family, though (`docs/split/design.md` §2.1), so the steps are now
//! registered beside the classes they upgrade: a family's `register` adds its
//! components' `migrations` to the [`Catalog`](crate::machine::Catalog), and
//! this table is the composed catalog's. The one-file answer is
//! `migrate/tests.rs`'s list of classes with steps, which a test keeps
//! honest.
//!
//! # The rule this file exists to enforce
//!
//! **Bump a class version and register its step in the same commit.** Not the
//! next one: the encoding is fresh in the author's mind exactly once, and a
//! step written later is written from a diff. [`DeviceClass`]'s `version` field
//! says the same thing at the point where the number lives.
//!
//! # When a bump should *not* get a step
//!
//! Migrations are for snapshots that exist, and writing one costs more than it
//! looks. Of the 97 classes an all-features build registers, **eighteen ship
//! above v1 with no step behind them** — 35 single-version hops, the deepest
//! being `cpu.x86` at v8 (the count when this was written; its v8 → v10
//! hops since have steps, under the rule below) and `cpu.i8086` at v6, then `cpu.mos6502` and
//! `nes.ppu` at v4. Writing those 35 is not the obvious good it sounds like.
//!
//! Two things have to be true before a step is worth having, and the second is
//! the binding one:
//!
//! 1. **Snapshots at the old version plausibly exist.** For roughly half of the
//!    eighteen they might: the browser build's `demo` feature set carries the
//!    NES, Game Boy, SMS, Apple 1 and PC/AT boards, and `rsemu_save` there is a
//!    button.
//! 2. **The old encoding can be reproduced faithfully enough to test the step.**
//!    §4.5 asks for a cross-version load from a *fixture*, and for a version
//!    nobody can still run a build of, the fixture would have to be synthesised
//!    from the same reading of `git log` that produced the step. The test would
//!    then confirm the author's belief about the old bytes rather than an old
//!    build's behaviour — and it is exactly the belief that is likely to be
//!    wrong.
//!
//! A wrong step is worse than no step. Today a bumped class refuses the old
//! chunk and names the gap; a step that misreads a v5 register file loads
//! happily and hands the guest a CPU whose flags are somebody's guess. So the
//! eighteen stay orphaned, deliberately, and what changes is the rule for the
//! next bump rather than the treatment of the last thirty-five.
//!
//! There is a second reason not to read too much into those numbers, and it is
//! worth knowing before anyone spends a week on retroactive steps: for a save
//! state in the wild, class versions are not the binding constraint. A snapshot
//! also carries a [`MachineShape`](crate::core::state::MachineShape), which is
//! device classes at instance paths plus region layout, and that has **no**
//! migration mechanism at all — adding a device to a board, or moving a region,
//! orphans every old save state of it however complete the version table is.
//! Boards change more often than chunk encodings do.
//!
//! That is deliberate rather than a second gap to fill, and it should not be
//! filled: [`core::state`](crate::core::state)'s "The shape has no migration,
//! and should not" makes the argument — a shape step would have to invent the
//! state of a device the guest's own drivers were never told about, and it is
//! not keyable anyway, since a snapshot header carries no board name and no
//! board revision to key it on.
//! `tests/crosshost_snapshot.rs`'s
//! `a_board_that_gained_a_device_refuses_its_older_save_states` pins the
//! refusal, and pins that it names the device.
//!
//! [`DeviceClass`]: crate::core::device::DeviceClass

use crate::core::error::Result;
use crate::core::state::Migrations;

/// Every upgrade step the classes in this build register: the composed
/// catalog's ([`catalog::compose`](crate::machine::catalog::compose)).
///
/// [`Machine::load`](crate::machine::Machine::load) calls this, so an ordinary
/// load already migrates. A caller with steps of its own — a tool converting a
/// snapshot, a test — should start from this table and add to it rather than
/// build one from scratch, or it loses the ones shipped here.
///
/// Cheap enough to build per load: a `BTreeMap` of function pointers and the
/// catalog it comes from, on a path that is about to walk every byte of guest
/// RAM.
///
/// # Errors
///
/// [`crate::Error::State`] if two classes register the same step, which is a
/// bug in a family's `register` rather than in any snapshot, or anything else
/// [`catalog::compose`](crate::machine::catalog::compose) refuses.
pub fn default_migrations() -> Result<Migrations> {
    Ok(crate::machine::catalog::compose()?.migrations().clone())
}

#[cfg(test)]
mod tests;
