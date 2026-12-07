use super::capture;
use crate::host::display::{Scanout, Surface};

/// The PC family composed alone, in the shape of the umbrella's
/// `machine::catalog` free functions these tests were written against: the
/// adapter's tests name the family they need (`docs/split/design.md` §2.5).
mod catalog {
    use crate::core::{Registry, Result};
    use crate::machine::{Bindings, Catalog, ClassTable};

    fn family() -> Catalog {
        let mut c = Catalog::new();
        crate::dev::pc::register(&mut c).expect("the PC family composes");
        c
    }

    pub(super) fn classes() -> ClassTable {
        family().classes().clone()
    }

    pub(super) fn bindings() -> Result<Bindings> {
        Ok(family().bindings().clone())
    }

    pub(super) fn registry() -> Result<Registry> {
        Ok(family().registry().clone())
    }
}

#[test]
fn an_intercepted_binding_hands_the_host_a_picture() {
    let mut options = crate::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(catalog::bindings().expect("this build's bindings"));
    assert!(
        capture::take(&options.realize.hosts).is_none(),
        "nothing has been built"
    );
    capture::install(&mut options).expect("the capture table is this build's");
    let registry = catalog::registry().expect("this build's registry");
    let machine = crate::machine::build(
        "one-adapter.machine",
        r#"
            machine "one-adapter" {
              osc dot = 28322000 Hz
              space port { width = 16, unassigned = open-bus }
              object vga "pc.video" { clock = dot / 9 }
              map port 0x03d4 size 0x0002 = vga.crtc-colour
            }
            "#,
        &registry,
        &options,
    )
    .expect("a machine with nothing but a display");
    assert_eq!(machine.name(), "one-adapter");

    let scanout = capture::take(&options.realize.hosts).expect("the constructor kept a handle");
    let mut surface = Surface::for_scanout(&scanout);
    scanout.capture(&mut surface);
    let info = scanout.info();
    assert_eq!(surface.width(), info.width);
    assert_eq!(surface.height(), info.height);
    // 80 columns of 9-pixel cells is the 720-wide text mode a VGA comes out
    // of reset in, which is the shape a `--screenshot` should produce.
    assert_eq!(info.width, 720, "80 columns of nine pixels");
}

/// A VGA whose guest changes the mode: the host follows both the shape and
/// the rate, and the rate is the clock forest's own answer.
#[test]
fn the_host_follows_a_mode_change_in_shape_and_in_period() {
    use crate::core::space::MemAttrs;
    use crate::core::value::Width;

    let mut options = crate::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(catalog::bindings().expect("this build's bindings"));
    capture::install(&mut options).expect("the capture table is this build's");
    let registry = catalog::registry().expect("this build's registry");
    let machine = crate::machine::build(
        "vga-adapter.machine",
        r#"
            machine "vga-adapter" {
              osc dot = 28322000 Hz
              space port { width = 16, unassigned = open-bus }
              space mem  { width = 32, unassigned = read-as-ones }
              object vga "pc.video" {
                clock = dot / 9, dot-clock = 28322000, model = "vga"
              }
              map port 0x03c0 size 0x0010 = vga.vga
              map port 0x03d4 size 0x0002 = vga.crtc-colour
              map mem 0x000a0000 size 0x20000 = vga.window
            }
            "#,
        &registry,
        &options,
    )
    .expect("a machine with nothing but a VGA");

    let scanout = capture::take_clocked(&options.realize.hosts, &machine)
        .expect("the constructor kept a handle");
    let info = scanout.info();
    assert_eq!((info.width, info.height), (720, 400), "mode 03h");
    // 100 character clocks by 449 lines at 28.322 MHz over nine.
    assert_eq!(
        scanout.frame_period_ns(),
        100 * 449 * 9_000_000_000 / 28_322_000
    );

    // What a mode set does: a wider line, more of them, eight-dot cells
    // and one scan line a row. Nothing here names a mode number.
    let port = machine.space("port").expect("the I/O space");
    let crtc = |index: u8, value: u8| {
        port.write(0x3d4, Width::U8, u64::from(index), MemAttrs::DEFAULT)
            .expect("the index register");
        port.write(0x3d5, Width::U8, u64::from(value), MemAttrs::DEFAULT)
            .expect("the data register");
    };
    crtc(0x11, 0x00); // unprotect 00h-07h
    crtc(0x00, 0x5f); // 100 character clocks
    crtc(0x01, 0x4f); // 80 displayed: 640 dots at eight a cell
    crtc(0x06, 0x0b); // vertical total 525
    crtc(0x07, 0x3e);
    crtc(0x09, 0x40); // one scan line a row
    crtc(0x12, 0xdf); // 480 displayed
    port.write(0x3c4, Width::U8, 0x01, MemAttrs::DEFAULT)
        .expect("the sequencer index");
    port.write(0x3c5, Width::U8, 0x01, MemAttrs::DEFAULT)
        .expect("eight dots a character clock");

    let info = scanout.info();
    assert_eq!((info.width, info.height), (640, 480), "the registers moved");
    assert_eq!(
        scanout.frame_period_ns(),
        100 * 525 * 9_000_000_000 / 28_322_000,
        "and so did the period: 525 lines at the same line rate"
    );
    let mut surface = Surface::new(crate::host::display::PixelFormat::RGBA8888, 1, 1);
    scanout.capture(&mut surface);
    assert_eq!(
        (surface.width(), surface.height()),
        (640, 480),
        "a capture reshapes the host's surface to the new mode"
    );
}
