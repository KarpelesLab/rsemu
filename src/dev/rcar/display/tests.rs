use super::*;
use crate::core::space::MemAttrs;
use crate::core::value::Width;

#[test]
fn a_described_board_reaches_a_host_surface_at_sixty_hertz() {
    let mut options = crate::machine::BuildOptions::new();
    options.classes.insert(crate::dev::rcar::du::schema());
    for s in crate::machine::builtin::schemas() {
        options.classes.insert(s);
    }
    crate::machine::builtin::bind(&mut options.bindings).expect("ram");
    capture::install(&mut options).expect("the interception installs");
    let mut registry = crate::core::Registry::new();
    crate::dev::rcar::du::register(&mut registry).expect("rcar.du");
    crate::machine::builtin::register(&mut registry).expect("ram");
    let text = concat!(
        "machine \"navi\" {\n",
        "  osc dclk = 37044000 Hz\n",
        "  space mem { width = 32 }\n",
        "  object sdram \"ram\" { size = 4M }\n",
        "  object du \"rcar.du\" { clock = dclk\n space = mem }\n",
        "  map mem 0x9e000000 size 4M = sdram\n",
        "  map mem 0xfff80000 size 0x40000 = du\n",
        "}\n"
    );
    let machine =
        crate::machine::build("navi.machine", text, &registry, &options).expect("the board builds");
    let scanout = capture::take(&options.realize.hosts, &machine).expect("the board has a DU");
    let mem = machine.space("mem").expect("mem");
    mem.write_bytes(0x9e00_0000, &[0x00, 0xf8], MemAttrs::DEFAULT)
        .unwrap();
    for (offset, value) in [
        (0x40u64, 0xc5u32),
        (0x44, 0x3e5),
        (0x48, 0x1f),
        (0x4c, 0x1ff),
        (0x50, 0x497),
        (0x58, 0x20c),
        (0x18, 0x8000_0000),
        (0x100, 0x4001),
        (0x104, 800),
        (0x110, 800),
        (0x114, 480),
        (0x120, 0x9e00_0000),
        (0x00, 0x100),
    ] {
        mem.write(
            0xfff8_0000 + offset,
            Width::U32,
            u64::from(value),
            MemAttrs::DEFAULT,
        )
        .unwrap();
    }
    let info = scanout.info();
    assert_eq!((info.width, info.height), (800, 480));
    assert_eq!(
        scanout.frame_period_ns(),
        16_666_666,
        "1176 x 525 at 37.044 MHz"
    );
    let mut surface = Surface::new(PixelFormat::RGB888, 1, 1);
    scanout.capture(&mut surface);
    assert_eq!((surface.width(), surface.height()), (800, 480));
    assert_eq!(surface.get(0, 0), Some([0xff, 0, 0]));
    assert_eq!(surface.get(1, 0), Some([0, 0, 0]));
}
