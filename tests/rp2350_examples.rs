//! The `rp2350a` board running Raspberry Pi's own example programs.
//!
//! pico-examples (BSD-3-Clause) built for `pico2`, each run from the real
//! boot ROM for a couple of guest seconds and held to the first things it
//! prints, with no access to an unmapped address. The list and what each must
//! print are in `tests/rp2350_examples/table.rs`; neither the programs nor
//! their images are in this repository:
//!
//! ```sh
//! scripts/fetch-testdata.sh rp2350
//! RSEMU_RP2350_DIR=testdata/rp2350 cargo test --release --test rp2350_examples
//! ```
//!
//! `RSEMU_RP2350_EXAMPLES_SURVEY=2000` additionally runs *every* image the
//! build produced for that many guest milliseconds and prints what each did
//! (`-- --nocapture survey`), which is how the list is drawn up.

#![cfg(all(feature = "machine-rp2350a", feature = "dev-usb-cdc-host"))]

use std::sync::Arc;

use rsemu::core::Captured;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::machine::realize::Bindings;

const PEEK: MemAttrs = MemAttrs::DEBUG.with_secure(true).with_privileged(true);

#[path = "rp2350_examples/shared.rs"]
mod shared;

/// Keep hold of the two Cortex-M33s, to say where they are.
fn capture(bindings: &mut Bindings) -> shared::Probe {
    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    Box::new(move || {
        cores
            .all()
            .iter()
            .enumerate()
            .map(|(n, cpu)| {
                let (faults, last) = cpu.bus_faults();
                // In a handler, the frame the first exception stacked: where
                // the program was when it went wrong.
                let msp = cpu.msp();
                let stacked = cpu.space().and_then(|space| {
                    space
                        .read(u64::from(msp) + 24, Width::U32, PEEK)
                        .ok()
                        .map(|pc| pc as u32)
                });
                format!(
                    "core {n}: pc={:#010x} lr={:#010x} exception={:?} asleep={} lockup={} \
                     bus faults={faults} (last at {last:#010x}) msp={msp:#010x} stacked pc={stacked:#x?}",
                    cpu.pc(),
                    cpu.reg(14),
                    cpu.current_exception(),
                    cpu.is_asleep(),
                    cpu.is_locked_up(),
                )
            })
            .collect::<Vec<_>>()
            .join("\n")
    })
}

#[test]
fn the_listed_pico_examples_print_what_they_print_on_a_pico_2() {
    shared::run_listed("rp2350a", "build-examples", &capture);
}

#[test]
fn survey() {
    shared::survey("rp2350a", "build-examples", &capture);
}
