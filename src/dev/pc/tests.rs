use super::*;
#[cfg(all(
    feature = "dev-pc-apic",
    feature = "dev-pc-hpet",
    feature = "dev-pc-video",
    feature = "dev-pc-floppy",
    feature = "dev-pc-ide"
))]
use crate::machine::ClassTable;
use crate::machine::ResolveOptions;
use crate::machine::resolve_file;
#[cfg(all(
    feature = "dev-pc-apic",
    feature = "dev-pc-hpet",
    feature = "dev-pc-video",
    feature = "dev-pc-floppy",
    feature = "dev-pc-ide"
))]
use crate::machine::validate::{ClassSchema, ValidateOptions, validate};
// Only the fallback schema below writes these out by hand; with the core
// compiled in it publishes its own.
#[cfg(all(
    feature = "dev-pc-apic",
    feature = "dev-pc-hpet",
    feature = "dev-pc-video",
    feature = "dev-pc-floppy",
    feature = "dev-pc-ide",
    not(feature = "cpu-x86")
))]
use crate::machine::validate::{PortDir, PropSchema};
use alloc::string::ToString;

/// What the PC board needs from the x86 core.
///
/// This used to be a specification written here because `cpu.i8086` was
/// registered but not *bound* — no `Instance` impl, no `bind`, no input
/// pins and no `schema` — so a machine file could not give it an address
/// space or wire an interrupt to it, and the board could not go in the
/// catalog. The core has that surface now, so this asks the core for its
/// own schema instead: one description, and no second copy to drift.
///
/// The board still validates against it here, because a chipset test that
/// checks its own machine file is worth having whether or not a CPU feature
/// is enabled.
#[cfg(all(
    feature = "dev-pc-apic",
    feature = "dev-pc-hpet",
    feature = "dev-pc-video",
    feature = "dev-pc-floppy",
    feature = "dev-pc-ide"
))]
fn x86_schema() -> ClassSchema {
    #[cfg(feature = "cpu-x86")]
    {
        crate::cpu::x86::schemas()
            .into_iter()
            .find(|s| s.class == "cpu.x86")
            .expect("the core publishes both of its class names")
    }
    // Without the core compiled in there is nothing to ask, and the board
    // still has to validate: the memory map and the wire graph are the
    // chipset's, not the processor's.
    #[cfg(not(feature = "cpu-x86"))]
    {
        ClassSchema::new("cpu.x86")
            .prop(PropSchema::new("model", crate::core::props::ValueKind::Str))
            .prop(PropSchema::new(
                "engine",
                crate::core::props::ValueKind::Str,
            ))
            .prop(PropSchema::new(
                "iospace",
                crate::core::props::ValueKind::Str,
            ))
            .port("intr", PortDir::In)
            .port("nmi", PortDir::In)
            .port("reset", PortDir::In)
            .port("a20", PortDir::In)
    }
}

#[cfg(all(
    feature = "dev-pc-apic",
    feature = "dev-pc-hpet",
    feature = "dev-pc-video",
    feature = "dev-pc-floppy",
    feature = "dev-pc-ide"
))]
fn classes() -> ClassTable {
    let mut table = ClassTable::new();
    for schema in crate::machine::builtin::schemas() {
        table.insert(schema);
    }
    for schema in schemas() {
        table.insert(schema);
    }
    table.insert(x86_schema());
    table
}

#[test]
fn the_board_parses_and_resolves() {
    let resolved = match resolve_file("pc-at.machine", PC_AT, &ResolveOptions::new()) {
        Ok(r) => r,
        Err(e) => panic!("{e}"),
    };
    assert_eq!(resolved.name, "pc-at");
    // Eight crystals, because the board has eight cans and they are eight
    // trees rather than dividers off one (`ROADMAP.md` §4.2). Six of them
    // are the AT's; the front-side bus the local APIC's timer counts and
    // the HPET's own 10 MHz can are the two an APIC-era board adds.
    assert_eq!(resolved.oscillators.len(), 8);
    // The 8254's input is not an integer number of hertz, which is the
    // whole reason the language takes rational frequency literals. Written
    // 105000000/88 because that is 14.31818 MHz over 12 and how the board
    // derives it; stored reduced, as 13125000/11.
    let pit = resolved
        .oscillators
        .iter()
        .find(|o| o.name == "pit")
        .expect("the timer's crystal");
    assert_eq!(pit.hz.denominator(), 11);
    assert_eq!(pit.hz.numerator(), 13125000);
    assert_eq!(resolved.spaces.len(), 2, "memory and I/O are separate");
}

// The board names a display and a floppy controller, so it can only be
// checked against a build that has them. A `dev-pc`-only build still parses
// it — the test above — which is the half that does not depend on features.
#[cfg(all(
    feature = "dev-pc-apic",
    feature = "dev-pc-hpet",
    feature = "dev-pc-video",
    feature = "dev-pc-floppy",
    feature = "dev-pc-ide"
))]
#[test]
fn the_board_validates_against_this_builds_classes() {
    // Everything the board names exists, every property is one its class
    // accepts, every `map` names a region the device publishes, and every
    // `wire` names a pin — with the x86 core's side of it stubbed above.
    let resolved =
        resolve_file("pc-at.machine", PC_AT, &ResolveOptions::new()).expect("it resolves");
    if let Err(d) = validate(&resolved, &classes(), &ValidateOptions::new()) {
        panic!("{}", d.message);
    }
}

#[test]
fn the_board_names_exactly_the_media_slots_it_documents() {
    // Two firmware sockets and four removable-or-fitted media. None of
    // them is required: the disks default to an empty bay, the floppy to an
    // empty drive and the CD-ROM to an open tray, so the only slot a user
    // *has* to fill is `bios`.
    //
    // Deduplicated, because `vgabios` is named **twice** and on purpose:
    // the legacy socket at 0xc0000 and the PCI card's expansion ROM are two
    // ways into the same video BIOS, and which one a firmware takes depends
    // on whether it knows what a 440FX is. A slot is a slot however many
    // objects read it.
    let resolved =
        resolve_file("pc-at.machine", PC_AT, &ResolveOptions::new()).expect("it resolves");
    let mut slots: alloc::vec::Vec<alloc::string::String> = resolved
        .objects
        .iter()
        .filter_map(|o| o.props.get("image"))
        .filter_map(|v| v.as_str().map(ToString::to_string))
        .collect();
    slots.sort();
    slots.dedup();
    assert_eq!(slots, ["bios", "cdrom", "floppy", "hd0", "hd1", "vgabios"]);
}
