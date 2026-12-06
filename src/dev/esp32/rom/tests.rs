//! The ROM model's tables.

use super::*;

#[test]
fn every_modelled_name_resolves_on_at_least_one_chip() {
    for (name, _) in table() {
        assert!(
            address_of(Chip::Esp32, name).is_some() || address_of(Chip::Esp32S3, name).is_some(),
            "`{name}` is in neither ROM's symbol table"
        );
    }
}

#[test]
fn the_tables_are_sorted_and_name_known_functions() {
    for chip in [Chip::Esp32, Chip::Esp32S3] {
        let syms = symbols(chip);
        assert!(syms.windows(2).all(|w| w[0].0 <= w[1].0), "{chip:?} sorted");
    }
    assert_eq!(address_of(Chip::Esp32, "ets_printf"), Some(0x4000_7d54));
    assert_eq!(
        address_of(Chip::Esp32S3, "ets_set_appcpu_boot_addr"),
        Some(0x4000_0720)
    );
    assert_eq!(symbol_at(Chip::Esp32, 0x4000_7d58), Some(("ets_printf", 4)));
    assert!(modelled_names(Chip::Esp32).len() > 100);
    assert!(modelled_names(Chip::Esp32S3).len() > 100);
}

#[test]
fn the_helpers_assemble_past_every_symbol() {
    for chip in [Chip::Esp32, Chip::Esp32S3] {
        let (h, code) = callout::assemble(helper_base(chip));
        let last = symbols(chip).last().map_or(0, |s| s.0);
        assert!(helper_base(chip) > last + 0x100, "{chip:?}");
        assert!(code.len() < 0xf00);
        assert_eq!(h.entries.len(), callout::KINDS.len());
        assert!(h.delay < h.entries[0].0 && h.next < h.result);
    }
}

#[test]
fn the_state_round_trips_through_a_snapshot() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    let rom = Rom::new(Chip::Esp32S3, 384 << 10, Arc::new(SpiBus::new()));
    rom.with_state(|s| {
        s.putc = [PUTC_UART, 0x4200_1234];
        s.console = 1;
        s.ticks_per_us = [160, 240];
        s.regi2c.insert(0x66_01_02, 7);
        s.rand = 99;
        s.sha = Some((1, [3; 8], alloc::vec![4, 5]));
        s.intr_ps = [0x60020, 0x60023];
        s.opi_mr[3] = 9;
        s.idrom = [0x30, 0x3d0];
        s.tinfl.insert(0x3fc0_0000, (alloc::vec![1, 2, 3], 2));
        s.callouts.insert(0x3fc8_0000, [5; callout::WORDS]);
    });
    let save = |r: &Rom| {
        let mut shape = MachineShape::new();
        shape.add_device("boot", "esp32.boot").unwrap();
        let mut w = StateWriter::new(shape);
        {
            let mut chunk = w.chunk("boot", "esp32.boot", 1).unwrap();
            r.save(&mut chunk).unwrap();
        }
        w.to_vec().unwrap()
    };
    let bytes = save(&rom);
    let other = Rom::new(Chip::Esp32S3, 384 << 10, Arc::new(SpiBus::new()));
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("boot", "esp32.boot", 1, &Migrations::new())
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    let a = other.state.lock().clone();
    let b = rom.state.lock().clone();
    assert_eq!(a, b);
    assert_eq!(save(&other), bytes, "identical state bytes");
}
