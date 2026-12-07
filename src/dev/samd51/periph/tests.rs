use super::*;

#[test]
fn lanes_cover_the_bytes_an_access_touches() {
    assert_eq!(lanes(0, 4), u32::MAX);
    assert_eq!(lanes(0, 1), 0xff);
    assert_eq!(lanes(2, 1), 0x00ff_0000);
    assert_eq!(lanes(2, 2), 0xffff_0000);
    assert_eq!(decode(0x16, 1), (0x14, 2, 0x00ff_0000));
    assert_eq!(decode(0x18, 4), (0x18, 0, u32::MAX));
    assert_eq!(merge(0x1122_3344, 0x00aa_0000, 0x00ff_0000), 0x11aa_3344);
}

/// A wired input pin delivers. The machine holds a net's sinks weakly,
/// so a block that handed out an `Input` it did not keep had every input
/// dropped as soon as it was wired: here the PORT's EXTINT0 routing must
/// reach the EIC through a real machine graph.
#[test]
fn a_wired_input_pin_receives_its_level() {
    let mut options = crate::machine::BuildOptions::new();
    for s in crate::dev::samd51::schemas()
        .into_iter()
        .chain(crate::machine::builtin::schemas())
    {
        options.classes.insert(s);
    }
    crate::dev::samd51::bind(&mut options.bindings).expect("bindings");
    crate::machine::builtin::bind(&mut options.bindings).expect("builtins");
    let mut registry = crate::core::Registry::new();
    crate::dev::samd51::register_classes(&mut registry).expect("classes");
    crate::machine::builtin::register(&mut registry).expect("builtins");
    let text = concat!(
        "machine \"m\" {\n",
        "  space mem { width = 32 }\n",
        "  object port \"samd51.port\" { }\n",
        "  object eic \"samd51.eic\" { }\n",
        "  map mem 0x41008000 size 0x200 = port\n",
        "  map mem 0x40002800 size 0x400 = eic\n",
        "  wire port.extint0 -> eic.extint0\n",
        "}\n"
    );
    let m = crate::machine::build("t.machine", text, &registry, &options).expect("it builds");
    let mem = m.space("mem").expect("the space");
    let poke = |addr: u64, width: crate::core::value::Width, v: u64| {
        mem.write(addr, width, v, MemAttrs::DEFAULT)
            .expect("it answers");
    };
    use crate::core::value::Width;
    // EXTINT0 senses a rising edge; the EIC on.
    poke(0x4000_281c, Width::U32, 1);
    poke(0x4000_2800, Width::U8, 2);
    // PA00 on function A (EXTINT0) with its pull-up: the pad rises.
    poke(0x4100_8040, Width::U8, 5);
    poke(0x4100_8018, Width::U32, 1);
    let flags = mem
        .read(0x4000_2814, Width::U32, MemAttrs::DEBUG)
        .expect("it answers");
    assert_eq!(flags & 1, 1, "the rising edge reached the EIC");
}
