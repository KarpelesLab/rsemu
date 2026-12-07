//! The RISC-V hart's part of the trace's `cpu` channel: its retirement and
//! translation statistics, per instance (`core::trace::cpu` has the seam; this
//! moved here from `host::trace`).

use alloc::format;

use crate::core::error::Result;
use crate::core::hosts::HostObjects;
use crate::core::trace::Table;
use crate::core::trace::cpu::{TraceHook, capture, captured, emit, kebab, label, paths_of};
use crate::machine::{BuildOptions, Machine};

use super::{CLASS, Hart};

/// The hook this core's `register` adds to a catalog.
pub const HOOK: TraceHook = TraceHook::new("cpu-riscv", install, collect);

fn install(options: &mut BuildOptions) -> Result<()> {
    capture(options, CLASS.name, Hart::from_props)
}

fn collect(machine: &Machine, hosts: &HostObjects, table: &mut Table) {
    let paths = paths_of(machine, CLASS.name);
    for (index, hart) in captured::<Hart>(hosts, CLASS.name).iter().enumerate() {
        let name = label(&paths, index);
        table.note(
            &name,
            &format!("engine={}", kebab(&format!("{:?}", hart.engine()))),
        );
        // `retired-total` is the architectural `minstret`, which counts
        // interpreted instructions too and is therefore *not* the
        // `retired` row below: that one is what retired inside a block,
        // and the two together are what says how much of a run the
        // translated engine actually carried.
        table.set(&format!("cpu.{name}.retired-total"), hart.instret());
        table.set(&format!("cpu.{name}.cycles"), hart.cycles());
        let Some(stats) = hart.jit_stats() else {
            continue;
        };
        let rows = [
            ("blocks", stats.blocks),
            ("compiled", stats.compiled),
            ("chained", stats.chained),
            ("translated", stats.translated),
            // Counted apart for the reason A64 counts them apart: a single
            // total lets one of the two mechanisms stop working while the
            // other holds the number up. The sum is reported too, so the
            // row means the same thing it does on x86.
            ("invalidated", stats.smc + stats.smc_interpreted),
            ("invalidated.in-block", stats.smc),
            ("invalidated.interpreted", stats.smc_interpreted),
            ("retired", stats.retired),
            ("interpreted", stats.interpreted),
            ("fast-loads", stats.fast_loads),
            ("fast-stores", stats.fast_stores),
        ];
        emit(table, &name, &rows);
    }
}
