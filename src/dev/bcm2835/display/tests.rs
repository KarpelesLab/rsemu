use super::*;
use crate::core::space::MemAttrs;
use crate::core::value::Width;

#[test]
fn a_described_board_reaches_a_host_surface_at_sixty_hertz() {
    let mut options = crate::machine::BuildOptions::new();
    options.classes.insert(crate::dev::bcm2835::mbox::schema());
    for s in crate::machine::builtin::schemas() {
        options.classes.insert(s);
    }
    crate::machine::builtin::bind(&mut options.bindings).expect("ram");
    capture::install(&mut options).expect("the interception installs");
    let mut registry = crate::core::Registry::new();
    crate::dev::bcm2835::mbox::register(&mut registry).expect("bcm2835.mbox");
    crate::machine::builtin::register(&mut registry).expect("ram");
    let text = concat!(
        "machine \"pi\" {\n",
        "  osc frame = 60 Hz\n",
        "  space mem { width = 32 }\n",
        "  object sdram \"ram\" { size = 16M }\n",
        "  object mbox \"bcm2835.mbox\" { clock = frame\n space = mem\n",
        "    ram-size = 16M\n gpu-mem = 4M }\n",
        "  map mem 0x00000000 size 16M = sdram\n",
        "  map mem 0x2000b880 size 0x40 = mbox\n",
        "}\n"
    );
    let mut machine =
        crate::machine::build("pi.machine", text, &registry, &options).expect("the board builds");
    let scanout = capture::take(&options.realize.hosts, &machine).expect("the board has one");
    assert_eq!(scanout.frame_period_ns(), 16_666_666);
    let mem = Arc::clone(machine.space("mem").expect("mem"));
    // A property request for a 2x1 32-bit RGB framebuffer.
    let words: [u32; 25] = [
        104,
        0, //
        0x0004_8003,
        8,
        0,
        2,
        1, //
        0x0004_8004,
        8,
        0,
        2,
        1, //
        0x0004_8005,
        4,
        0,
        32, //
        0x0004_8006,
        4,
        0,
        1, //
        0x0004_0001,
        8,
        0,
        4096,
        0,
    ];
    let mut bytes: alloc::vec::Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    bytes.extend_from_slice(&[0; 4]);
    mem.write_bytes(0x1000, &bytes, MemAttrs::DEFAULT).unwrap();
    mem.write(0x2000_b8a0, Width::U32, 0x1008, MemAttrs::DEFAULT)
        .unwrap();
    let mut base = [0u8; 4];
    mem.read_bytes(0x1000 + 23 * 4, &mut base, MemAttrs::DEFAULT)
        .unwrap();
    let base = u64::from(u32::from_le_bytes(base));
    mem.write_bytes(base, &[0, 0, 0xff, 0, 0xff, 0, 0, 0], MemAttrs::DEFAULT)
        .unwrap();

    let info = scanout.info();
    assert_eq!((info.width, info.height), (2, 1));
    let before = scanout.frame_counter();
    machine
        .run_for(crate::core::clock::GlobalTime::from_nanos(100_000_000))
        .expect("runs");
    assert!(
        scanout.frame_counter() >= before + 5,
        "frames advance on the frame clock"
    );
    let mut surface = Surface::new(PixelFormat::RGB888, 1, 1);
    scanout.capture(&mut surface);
    assert_eq!(surface.get(0, 0), Some([0, 0, 0xff]));
    assert_eq!(surface.get(1, 0), Some([0xff, 0, 0]));
}
