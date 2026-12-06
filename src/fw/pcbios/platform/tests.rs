use super::*;

/// A two-processor AT, built the way `tests/kvm_pc_at_smp.rs` builds one.
#[cfg(feature = "dev-pc")]
fn two_processor_at() -> String {
    let text = String::from(crate::dev::pc::PC_AT);
    super::super::tests::add_second_processor(&text)
}

#[test]
#[cfg(feature = "dev-pc")]
fn the_default_is_the_board_it_claims_to_be() {
    // `Platform::at` is the one hard-coded description in this module, and
    // this is what stops it from drifting away from the file it describes.
    let derived = Platform::from_machine("pc-at.machine", crate::dev::pc::PC_AT)
        .expect("the shipped board resolves");
    assert_eq!(derived, Platform::at());
}

#[test]
#[cfg(feature = "dev-pc")]
fn a_second_processor_in_the_description_is_a_second_processor_in_the_tables() {
    let text = two_processor_at();
    let derived = Platform::from_machine("pc-at-smp.machine", &text).expect("it resolves");
    assert_eq!(derived.processor_count(), 2);
    assert!(derived.processors[0].bootstrap);
    assert!(!derived.processors[1].bootstrap);
    assert_eq!(derived.processors[0].apic_id, 0);
    assert_eq!(derived.processors[1].apic_id, 1);
    // The I/O APIC's ID moved out of the second APIC's way, and the table
    // follows it rather than restating 1.
    assert_eq!(derived.ioapic.expect("an I/O APIC").id, 2);
    // Everything else is the same board.
    assert_eq!(derived.interrupts, Platform::at().interrupts);
    assert_eq!(derived.lapic, Platform::at().lapic);
}

/// The shipped two-processor board, whose second processor reaches its own
/// APIC through a `window` region rather than a `regs` one — which is
/// precisely what this survey has to keep finding, or the tables would send
/// an operating system somewhere the board decodes nothing.
#[test]
#[cfg(feature = "machine-pc-at-smp")]
fn the_architectural_page_is_found_through_a_window_too() {
    let text = crate::machine::catalog::PC_AT_SMP.source;
    let derived =
        Platform::from_machine("pc-at-smp.machine", text).expect("the shipped board resolves");
    assert_eq!(derived.processor_count(), 2);
    // Read off `map mem 0xfee00000 … = lapic0.window`. The uniprocessor
    // board maps `lapic0.regs` at the same address and reports the same
    // number, which is the point: the table follows the machine either way.
    assert_eq!(derived.lapic, 0xfee0_0000);
    assert_eq!(derived.lapic, Platform::at().lapic);
}

#[test]
#[cfg(feature = "dev-pc")]
fn the_timer_offset_is_read_off_the_wires() {
    let derived = Platform::from_machine("pc-at.machine", crate::dev::pc::PC_AT)
        .expect("the shipped board resolves");
    // `pit0.out0 -> pic1.ir0` and `pit0.out0 -> ioapic.irq2` in one file:
    // the AT's timer is ISA IRQ0 and global system interrupt 2, and neither
    // number is written in this crate.
    assert!(
        derived
            .interrupts
            .contains(&IsaInterrupt { irq: 0, gsi: 2 })
    );
    // The RTC is IRQ8 on the slave, and identity-mapped.
    assert!(
        derived
            .interrupts
            .contains(&IsaInterrupt { irq: 8, gsi: 8 })
    );
}

/// A description is user input, and the survey reads it before anything
/// has checked a pin name against the class that owns it: `ir250` on the
/// slave used to be `250 + 8` in a `u8`, which is a panic in a debug build
/// and IRQ 2 in a release one. An 8259A has eight inputs; anything else
/// is not an ISA interrupt and is not published.
#[test]
#[cfg(feature = "dev-pc")]
fn a_pin_that_is_not_one_of_an_8259as_eight_inputs_is_not_an_isa_interrupt() {
    const RTC: &str = "wire cmos.irq    -> pic2.ir0 ";
    assert!(crate::dev::pc::PC_AT.contains(RTC), "the RTC's wire moved");
    for pin in ["ir250", "ir8"] {
        let text = crate::dev::pc::PC_AT.replace(RTC, &format!("wire cmos.irq -> pic2.{pin} "));
        // Whether the description resolves at all is the resolver's
        // business; what must not happen is a panic or an invented IRQ.
        if let Ok(derived) = Platform::from_machine("pc-at.machine", &text) {
            assert!(
                derived.interrupts.iter().all(|i| i.irq != 8 && i.irq < 16),
                "{pin} was published as an ISA interrupt: {:?}",
                derived.interrupts
            );
        }
    }
}

#[test]
fn a_machine_with_no_processor_is_refused() {
    let text = "machine \"empty\" { space mem { width = 32 } }";
    let err = Platform::from_machine("empty.machine", text).expect_err("no processor");
    assert!(format!("{err}").contains("no processor"), "{err}");
}

#[test]
fn the_product_identification_is_blank_filled_to_twelve() {
    assert_eq!(&product_id("pc-at"), b"pc-at       ");
    assert_eq!(&product_id("a-very-long-machine-name"), b"a-very-long-");
}
