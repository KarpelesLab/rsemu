use super::*;

/// A programmable beam changes both the picture's shape and the field's
/// length; the adapter follows both, and the period stays the exact
/// rational of colour clocks over the 7M rate.
#[test]
fn a_programmed_raster_changes_the_geometry_and_the_period_stays_exact() {
    use crate::dev::amiga::denise::{Fetch, Line, Raster, Revision, Standard};

    let video = Arc::new(Video::with_revision(Standard::Pal, Revision::Ecs));
    // An A500's crystal over four.
    let scanout = DeniseScanout::new(Arc::clone(&video), Some((28_375_160, 4)));
    let field = |lines: u16, clocks: u16| {
        for vpos in 0..lines {
            video.line(&Line {
                vpos,
                clocks,
                fetch: Fetch::default(),
            });
        }
        video.field(true);
    };
    field(313, 227);
    let info = scanout.info();
    assert_eq!((info.width, info.height), (800, 568));
    // 313 × 227 counts × 2 ticks of 7 093 790 Hz.
    assert_eq!(scanout.frame_period_ns(), 20_031_887);

    video.raster(Raster {
        first_line: 30,
        lines: 480,
        first_clock: 20,
        clocks: 90,
        line_clocks: 114,
    });
    field(525, 114);
    let info = scanout.info();
    assert_eq!((info.width, info.height), (360, 480));
    assert_eq!(scanout.frame_period_ns(), 16_873_913);
    let mut surface = Surface::new(PixelFormat::RGB888, 1, 1);
    scanout.capture(&mut surface);
    assert_eq!(
        (surface.info().width, surface.info().height),
        (360, 480),
        "capture reshapes to the field's picture"
    );
}

/// An 8362's picture reaches the host as it always did: the chip now
/// expands its four-bit guns itself, and the adapter's old expansion of the
/// same colour register gives the same bytes.
#[test]
fn an_ocs_picture_comes_out_byte_for_byte_as_before() {
    use crate::dev::amiga::denise::{Fetch, Line, Standard};

    let video = Arc::new(Video::new(Standard::Pal));
    let scanout = DeniseScanout::new(Arc::clone(&video), None);
    // A colour written the way a copper would write it, then one pixel's
    // bytes compared against the adapter's old expansion of it.
    let custom = crate::dev::amiga::regs::lookup(0x180).expect("COLOR00");
    crate::dev::amiga::custom::CustomChip::write(
        &*video,
        custom,
        0x0f80,
        crate::dev::amiga::custom::Origin::cpu(),
    );
    for vpos in 0..313 {
        video.line(&Line {
            vpos,
            clocks: 227,
            fetch: Fetch::default(),
        });
    }
    let mut surface = Surface::new(PixelFormat::RGB888, 1, 1);
    scanout.capture(&mut surface);
    let mut row = [0u16; 1];
    video.read_row(100, &mut row);
    assert_eq!(row[0], 0x0f80, "the twelve-bit view is the register");
    assert_eq!(surface.get(0, 100), Some(rgb12_to_rgb888(0x0f80)));
}

#[test]
fn four_bits_a_gun_stretch_to_the_full_byte() {
    assert_eq!(rgb12_to_rgb888(0x0000), [0, 0, 0]);
    assert_eq!(rgb12_to_rgb888(0x0fff), [255, 255, 255]);
    assert_eq!(rgb12_to_rgb888(0x0f80), [255, 136, 0]);
    assert_eq!(rgb12_to_rgb888(0x0123), [17, 34, 51]);
}
