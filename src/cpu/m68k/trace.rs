//! The 68000 core's part of the trace's `cpu` channel: its translation
//! statistics and its decline histogram, per instance (`core::trace::cpu` has
//! the seam; this moved here from `host::trace`).
//!
//! No `jit` in the gate for the hook itself: the m68k frontend runs its blocks
//! on the portable IR backend and has no host code generator, so
//! `cpu-m68k-lift` alone is what makes there be anything to capture. The rows
//! are written only with `jit` as well, as they always were.

#[cfg(feature = "jit")]
use alloc::format;

use crate::core::error::Result;
use crate::core::hosts::HostObjects;
use crate::core::trace::Table;
use crate::core::trace::cpu::{TraceHook, capture};
#[cfg(feature = "jit")]
use crate::core::trace::cpu::{captured, emit, kebab, label, paths_of, row_name};
use crate::machine::{BuildOptions, Machine};

use super::{CLASS, M68k};

/// The hook this core's `register` adds to a catalog.
pub const HOOK: TraceHook = TraceHook::new("cpu-m68k", install, collect);

fn install(options: &mut BuildOptions) -> Result<()> {
    capture(options, CLASS.name, M68k::from_props)
}

#[cfg(not(feature = "jit"))]
fn collect(_machine: &Machine, _hosts: &HostObjects, _table: &mut Table) {}

#[cfg(feature = "jit")]
fn collect(machine: &Machine, hosts: &HostObjects, table: &mut Table) {
    let paths = paths_of(machine, CLASS.name);
    for (index, cpu) in captured::<M68k>(hosts, CLASS.name).iter().enumerate() {
        let name = label(&paths, index);
        table.note(
            &name,
            &format!("engine={}", kebab(&format!("{:?}", cpu.engine()))),
        );
        let Some(stats) = cpu.jit_stats() else {
            continue;
        };
        // Spelled the way the other three cores spell them, so one script
        // can ask any board the same question — with the two rows this
        // core has and they do not: `faults`, because a fault here hands
        // the instruction back to the interpreter rather than being
        // delivered from the block, and `declined`, because the subset
        // has real exclusions and how often a run ends at one is the
        // question `lift`'s ledger turns on.
        let rows = [
            ("blocks", stats.executed),
            ("compiled", stats.compiled),
            ("chained", stats.chained),
            ("linked", stats.linked),
            ("translated", stats.lifted),
            // Counted apart for the reason the other cores count them
            // apart: a single total lets one of the two mechanisms stop
            // working while the other holds the number up.
            ("invalidated", stats.invalidated),
            ("invalidated.in-block", stats.invalidated_in_block),
            ("invalidated.interpreted", stats.invalidated_interpreted),
            ("retired", stats.retired),
            ("interpreted", stats.interpreted),
            ("faults", stats.faults),
            ("spent", stats.spent),
            ("declined", stats.declined),
        ];
        emit(table, &name, &rows);
        // And the histogram: one row per `(category, mnemonic)`, which is
        // the number that says *what* to lift next rather than that there
        // is something. `M68k::jit_declines` orders it.
        let Some(declines) = cpu.jit_declines() else {
            continue;
        };
        let mut by_reason = alloc::collections::BTreeMap::new();
        for row in &declines {
            table.set(
                &format!(
                    "cpu.{name}.decline.{}.{}",
                    row.reason.name(),
                    // A mnemonic is upper case and has no whitespace in
                    // it, but `Op::mnemonic` is the ISA's string and not
                    // this module's, and a row is two whitespace-separated
                    // fields with no quoting — so the format is defended
                    // here rather than assumed, exactly as the collector's
                    // `mmio` channel defends a region's name.
                    row_name(row.what)
                ),
                row.count,
            );
            *by_reason.entry(row.reason).or_insert(0u64) += row.count;
        }
        for (reason, count) in by_reason {
            table.set(&format!("cpu.{name}.decline.{}", reason.name()), count);
        }
    }
}
