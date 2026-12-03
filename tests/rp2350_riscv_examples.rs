//! The `rp2350a-riscv` board running Raspberry Pi's own example programs:
//! `tests/rp2350_examples.rs` on the Hazard3 pair, with the same list
//! (`tests/rp2350_examples/table.rs`) less what is Arm-only.
//!
//! ```sh
//! scripts/fetch-testdata.sh rp2350
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_riscv_examples
//! ```

#![cfg(all(feature = "machine-rp2350a-riscv", feature = "dev-usb-cdc-host"))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::cpu::riscv::Hart;
use rsemu::machine::realize::Bindings;

#[path = "rp2350_examples/shared.rs"]
mod shared;

/// Keep hold of the two Hazard3s, to say where they are.
fn capture(bindings: &mut Bindings) -> shared::Probe {
    let cores: Arc<Captured<Hart>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    bindings.replace("cpu.riscv", move |props| {
        let cpu = Arc::new(Hart::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    Box::new(move || {
        cores
            .all()
            .iter()
            .enumerate()
            .map(|(n, cpu)| {
                let csrs = cpu.csrs();
                format!(
                    "core {n}: pc={:#010x} ra={:#010x} mcause={:#x} mepc={:#010x} asleep={} \
                     bus faults={}",
                    cpu.pc(),
                    cpu.x(1) as u32,
                    csrs.mcause,
                    csrs.mepc,
                    cpu.is_asleep(),
                    cpu.bus_faults(),
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    })
}

#[test]
fn the_listed_pico_examples_print_what_they_print_on_the_hazard3_pair() {
    shared::run_listed("rp2350a-riscv", "build-examples-riscv", &capture);
}

#[test]
fn survey() {
    shared::survey("rp2350a-riscv", "build-examples-riscv", &capture);
}
