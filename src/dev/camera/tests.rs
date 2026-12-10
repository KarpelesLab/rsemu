use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;

use super::dvp::CameraSensor;
use super::*;
use crate::bus::i2c::{Ack, Address, Direction};
use crate::core::device::Device;
use crate::core::hosts::HostObjects;
use crate::core::props::Props;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::{Level, Wire, WireId};

fn sensor(model: &str) -> Sensor {
    Sensor::new(&Props::new().with("model", model)).expect("a model this tree has")
}

fn write(s: &Sensor, bytes: &[u8]) {
    let t = s.slave();
    let addr = Address::Seven(s.model().address());
    assert_eq!(t.address(addr, Direction::Write), Ack::Ack);
    for b in bytes {
        t.write(*b);
    }
    t.stop();
}

fn read(s: &Sensor, reg: u8) -> u8 {
    let t = s.slave();
    let addr = Address::Seven(s.model().address());
    t.address(addr, Direction::Write);
    t.write(reg);
    t.address(addr, Direction::Read);
    let v = t.read();
    t.read_ack(Ack::Nack);
    t.stop();
    v
}

/// What each model's ID registers read, as a driver probes them.
#[test]
fn every_model_reports_its_chip_id() {
    let ov = |m: &str| {
        let s = sensor(m);
        if m == "ov2640" {
            write(&s, &[0xff, 0x01]);
        }
        (
            u16::from(read(&s, 0x0a)) << 8 | u16::from(read(&s, 0x0b)),
            read(&s, 0x1c),
            read(&s, 0x1d),
        )
    };
    assert_eq!(ov("ovm7690"), (0x7691, 0x7f, 0xa2));
    assert_eq!(ov("ov7740"), (0x7740, 0x7f, 0xa2));
    assert_eq!(ov("ov2640"), (0x2641, 0x7f, 0xa2));

    assert_eq!(read(&sensor("gc0308"), 0x00), 0x9b);
    let gc0328 = sensor("gc0328");
    write(&gc0328, &[0xfe, 0x00]);
    assert_eq!(read(&gc0328, 0xf0), 0x9d);
    let gc2145 = sensor("gc2145");
    write(&gc2145, &[0xfe, 0x02]);
    assert_eq!(
        (
            read(&gc2145, 0xf0),
            read(&gc2145, 0xf1),
            read(&gc2145, 0xfe)
        ),
        (0x21, 0x45, 0x02),
        "the system registers are in every page"
    );

    for m in Model::ALL {
        assert_eq!(Model::parse(m.name()).unwrap(), m);
        assert!(m.address() < 0x80);
    }
    assert!(Model::parse("ov5640").is_err());
    let s = Sensor::new(
        &Props::new()
            .with("model", "gc2145")
            .with("chip-id", 0x2155u64),
    )
    .unwrap();
    assert_eq!(
        (read(&s, 0xf0), read(&s, 0xf1)),
        (0x21, 0x55),
        "the datasheet's ID"
    );
}

#[test]
fn id_registers_are_read_only_and_a_soft_reset_restores_defaults() {
    let s = sensor("ov7740");
    write(&s, &[0x0a, 0x00, 0x00]);
    assert_eq!(read(&s, 0x0a), 0x77);
    write(&s, &[0x31, 0x50]);
    assert_eq!(read(&s, 0x31), 0x50);
    write(&s, &[0x12, 0x80]);
    assert_eq!(read(&s, 0x31), 0xa0, "COM7/REG12 SRST");

    let g = sensor("gc0308");
    write(&g, &[0x24, 0x06]);
    write(&g, &[0xfe, 0x80]);
    assert_eq!(read(&g, 0x24), 0xa2, "0xFE soft reset");
}

#[test]
fn pwdn_and_resetb_silence_the_part() {
    let s = sensor("ovm7690");
    let pwdn = s.sink(sensor::PWDN_PIN, &[WireId(1)]).unwrap();
    pwdn.sink.set_level(WireId(1), pwdn.line, Level::High);
    assert_eq!(
        s.slave().address(Address::Seven(0x21), Direction::Write),
        Ack::Nack
    );
    assert!(s.core().frame().is_none());
    pwdn.sink.set_level(WireId(1), pwdn.line, Level::Low);
    assert!(s.core().frame().is_some());

    write(&s, &[0xcd, 0x40]);
    let rst = s.sink(sensor::RESETB_PIN, &[WireId(2)]).unwrap();
    rst.sink.set_level(WireId(2), rst.line, Level::Low);
    assert!(s.core().frame().is_none());
    rst.sink.set_level(WireId(2), rst.line, Level::High);
    assert_eq!(read(&s, 0xcd), 0x80, "held at defaults while in reset");
}

#[test]
fn a_wired_resetb_starts_where_its_net_idles() {
    // A net starts low and delivers only a change, so a driver that comes up
    // low (the K210 DVP's reset bit, clear at power-on) delivers nothing. The
    // part has to be held in reset from the moment the pin is wired, or a
    // restore, whose sweep delivers the level, finds a different part from
    // the one that was saved (m5stickv and maix-amigo in the catalog's
    // resume test).
    let s = sensor("ov7740");
    assert!(s.core().frame().is_some(), "unwired, the part runs");
    let pin = s.sink(sensor::RESETB_PIN, &[WireId(2)]).unwrap();
    let net = Wire::builder()
        .source(WireId(2))
        .sink_weak(Arc::downgrade(&pin.sink), pin.line)
        .build();
    net.set(WireId(2), Level::Low);
    assert!(s.core().frame().is_none(), "held in reset by the idle net");
    net.set(WireId(2), Level::High);
    assert!(s.core().frame().is_some(), "released when the driver rises");
}

#[test]
fn a_net_holding_pwdn_and_resetb_weakly_still_reaches_them() {
    // A machine's nets hold every sink weakly (`core::device`); a pin built in
    // `sink` and kept by nobody was dead before the first edge.
    let s = sensor("ovm7690");
    let net = |name, src| {
        let pin = s.sink(name, &[src]).unwrap();
        Wire::builder()
            .source(src)
            .sink_weak(Arc::downgrade(&pin.sink), pin.line)
            .build()
    };
    let pwdn = net(sensor::PWDN_PIN, WireId(1));
    let rst = net(sensor::RESETB_PIN, WireId(2));
    // A net starts low and delivers only a change: raise RESETB first, as
    // the realize sweep does.
    rst.set(WireId(2), Level::High);
    pwdn.set(WireId(1), Level::High);
    assert!(s.core().frame().is_none(), "powered down");
    pwdn.set(WireId(1), Level::Low);
    assert!(s.core().frame().is_some());
    rst.set(WireId(2), Level::Low);
    assert!(s.core().frame().is_none(), "held in reset");
    rst.set(WireId(2), Level::High);
    assert!(s.core().frame().is_some());
}

#[test]
fn bt601_converts_the_extremes() {
    assert_eq!(luma(0, 0, 0), 16);
    assert_eq!(luma(255, 255, 255), 235);
    assert_eq!(
        (chroma_b(128, 128, 128), chroma_r(128, 128, 128)),
        (128, 128)
    );
    assert_eq!(chroma_b(0, 0, 255), 240);
    assert_eq!(chroma_r(255, 0, 0), 240);
}

#[test]
fn render_converts_scales_and_orients() {
    // A 2x1 picture: red, then blue.
    let img = Image::rgb888(2, 1, vec![255, 0, 0, 0, 0, 255]).unwrap();
    let rgb = render(
        Some(&img),
        &Render::new(PixelFormat::Rgb565 { swap: false }, 4, 2),
    );
    assert_eq!(rgb.len(), 2);
    assert_eq!(rgb[0], vec![0xf8, 0x00, 0xf8, 0x00, 0x00, 0x1f, 0x00, 0x1f]);
    let mirrored = render(
        Some(&img),
        &Render::new(PixelFormat::Rgb565 { swap: true }, 2, 1).oriented(true, false),
    );
    assert_eq!(mirrored[0], vec![0x1f, 0x00, 0x00, 0xf8]);

    let yuv = render(
        Some(&img),
        &Render::new(PixelFormat::Yuv422(YuvOrder::Yuyv), 2, 1),
    );
    let (y0, y1) = (luma(255, 0, 0), luma(0, 0, 255));
    assert_eq!(yuv[0][0], u16::from(y0));
    assert_eq!(yuv[0][2], u16::from(y1));
    let uyvy = render(
        Some(&img),
        &Render::new(PixelFormat::Yuv422(YuvOrder::Uyvy), 2, 1),
    );
    assert_eq!((uyvy[0][1], uyvy[0][3]), (u16::from(y0), u16::from(y1)));

    let grey = Image::gray8(1, 1, vec![200]).unwrap();
    let y8 = render(Some(&grey), &Render::new(PixelFormat::Y8, 3, 3));
    assert!(
        y8.iter()
            .flatten()
            .all(|&v| v == u16::from(luma(200, 200, 200)))
    );
    let raw10 = render(
        Some(&grey),
        &Render::new(PixelFormat::Raw10(Bayer::Bggr), 2, 2),
    );
    assert_eq!(raw10[0][0], (200 << 2) | (200 >> 6));

    let bars = render(
        None,
        &Render::new(PixelFormat::Y8, 8, 1).with_test_pattern(true),
    );
    assert_eq!(bars[0][0], u16::from(luma(255, 255, 255)));
    assert_eq!(bars[0][7], u16::from(luma(0, 0, 0)));
    assert!(
        render(None, &Render::new(PixelFormat::Y8, 2, 1))[0]
            .iter()
            .all(|&v| v == 16)
    );
}

#[test]
fn jpeg_is_passed_through_never_made() {
    let jpeg = Image::jpeg(4, 4, (0u8..20).collect());
    let lines = render(Some(&jpeg), &Render::new(PixelFormat::Jpeg, 4, 4));
    assert_eq!(lines.len(), 3, "chunks of 2 x width bytes");
    assert_eq!(flatten(&lines), (0u8..20).collect::<Vec<_>>());
    let not_jpeg = Image::gray8(1, 1, vec![0]).unwrap();
    assert!(render(Some(&not_jpeg), &Render::new(PixelFormat::Jpeg, 4, 4)).is_empty());

    // The OV2640 in JPEG mode.
    let s = sensor("ov2640");
    write(&s, &[0xff, 0x00]);
    write(&s, &[0x05, 0x00]);
    write(&s, &[0xda, 0x10]);
    s.core().scene().show(Some(jpeg));
    let frame = s.core().frame().unwrap();
    assert!(frame.jpeg);
    assert_eq!(
        frame.line_samples,
        352 * 2,
        "the line period stays the window's"
    );
}

#[test]
fn an_image_survives_its_payload() {
    for img in [
        Image::rgb888(2, 2, (0u8..12).collect()).unwrap(),
        Image::gray8(3, 1, vec![1, 2, 3]).unwrap(),
        Image::jpeg(9, 9, vec![0xff, 0xd8, 0xff, 0xd9]),
    ] {
        assert_eq!(Image::decode(&img.encode()).unwrap(), img);
    }
    assert!(Image::decode(&[1, 0]).is_err());
    assert!(Image::rgb888(2, 2, vec![0; 11]).is_err());
    assert!(Image::gray8(0, 1, vec![]).is_err());
}

#[test]
fn the_scene_is_one_object_per_name_and_a_recorded_payload_shows_it() {
    let hosts = Arc::new(HostObjects::new());
    let props = Props::new()
        .with("model", "gc0308")
        .with("scene", "qr")
        .with_hosts(Arc::clone(&hosts));
    let s = Sensor::new(&props).unwrap();
    let scene = scene::open(&hosts, "qr").unwrap();
    assert!(Arc::ptr_eq(&scene, s.core().scene()));
    let img = Image::gray8(2, 2, vec![255, 0, 0, 255]).unwrap();
    scene::sink(&scene).deliver(&scene::payload(Some(&img)));
    assert_eq!(scene.image().as_deref(), Some(&img));
    scene::sink(&scene).deliver(&[]);
    assert!(scene.image().is_none());
    assert_eq!(scene::channel("qr").to_string(), "camera:qr");
}

#[test]
fn gc0308_streams_only_with_its_outputs_enabled_and_decodes_its_window() {
    let s = sensor("gc0308");
    assert!(s.core().frame().is_none(), "output_en is 0 at reset");
    write(&s, &[0x25, 0x0f]);
    let frame = s.core().frame().unwrap();
    assert_eq!((frame.lines.len(), frame.line_samples), (480, 640 * 2));
    assert_eq!(frame.timing.h_blank, 0x6a);
    assert!(frame.timing.hsync_high_valid && !frame.timing.vsync_high_blank);
    // A 160x120 RGB565 crop.
    write(&s, &[0x24, 0x06]);
    write(&s, &[0x46, 0x80, 0, 0, 0, 120, 0, 160]);
    let (r, _, _) = s.core().output();
    assert_eq!(
        (r.format, r.width, r.height),
        (PixelFormat::Rgb565 { swap: false }, 160, 120)
    );
}

#[test]
fn the_frame_follows_the_scene_and_is_cached_until_it_changes() {
    let s = sensor("ov7740");
    let a = s.core().frame().unwrap();
    let b = s.core().frame().unwrap();
    assert!(Arc::ptr_eq(&a, &b), "converted once");
    s.core()
        .scene()
        .show(Some(Image::gray8(1, 1, vec![255]).unwrap()));
    let c = s.core().frame().unwrap();
    assert!(!Arc::ptr_eq(&a, &c));
    assert_eq!(c.lines[0][0], u16::from(luma(255, 255, 255)));
}

fn save(s: &Sensor) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("cam", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("cam", CLASS.name, CLASS.version).unwrap();
        s.save(&mut chunk).unwrap();
    }
    wr.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_with_the_picture() {
    for model in MODEL_NAMES {
        let s = sensor(model);
        write(&s, &[0xfe, 0x01]);
        write(&s, &[0x12, 0x04]);
        write(&s, &[0x40, 0x55]);
        s.core()
            .scene()
            .show(Some(Image::gray8(2, 1, vec![9, 99]).unwrap()));
        let bytes = save(&s);
        let back = sensor(model);
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("cam", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        assert_eq!(save(&back), bytes, "{model}");
        assert_eq!(back.core().scene().image(), s.core().scene().image());
        assert_eq!(back.core().frame(), s.core().frame(), "{model}");
    }
}

#[test]
fn ovm7690_decodes_the_scaler_input_window() {
    let s = sensor("ovm7690");
    let (r, _, _) = s.core().output();
    assert_eq!((r.width, r.height), (640, 480));
    assert_eq!(r.crop, Some(Crop::new(640, 480, 0, 0, 640, 480)));
    // Foundation Passport v2.4.0's values: 576x480 in, 396x330 out, and
    // its readout window, which is stored and read back.
    write(&s, &[0x17, 0x69, 0xa4, 0x0c, 0xf6]);
    write(&s, &[0xc8, 0x02, 0x40, 0x01, 0xe0, 0x01, 0x8c, 0x01, 0x4a]);
    let (r, _, _) = s.core().output();
    assert_eq!((r.width, r.height), (396, 330));
    assert_eq!(r.crop, Some(Crop::new(640, 480, 32, 0, 576, 480)));
    assert_eq!(
        [0x17, 0x18, 0x19, 0x1a].map(|reg| read(&s, reg)),
        [0x69, 0xa4, 0x0c, 0xf6]
    );

    // The scene fills the array and the window leaves its edges out: black
    // in the outer 32 columns of each side, white inside, is all white.
    let grey: Vec<u8> = (0..480)
        .flat_map(|_| (0..640u32).map(|x| if (32..608).contains(&x) { 255 } else { 0 }))
        .collect();
    s.core()
        .scene()
        .show(Some(Image::gray8(640, 480, grey).unwrap()));
    write(&s, &[0x12, 0x01]);
    let frame = s.core().frame().unwrap();
    assert_eq!(frame.lines.len(), 330);
    assert!(frame.lines.iter().flatten().all(|&v| v == 255));
}

#[test]
fn modules_scaled_by_0_6875_keep_one_width_in_averaged_grey() {
    // Black modules 4 scene pixels wide, every 8 pixels, on white: what the
    // Passport's 576 -> 396 scaler makes 2.75 output pixels a module.
    let grey: Vec<u8> = (0..480)
        .flat_map(|_| (0..640u32).map(|x| if x % 8 < 4 { 0 } else { 255 }))
        .collect();
    let img = Image::gray8(640, 480, grey).unwrap();
    let r = Render::new(PixelFormat::Raw8(Bayer::Bggr), 396, 330)
        .with_crop(Crop::centred(640, 480, 576, 480));
    let lines = render(Some(&img), &r);
    assert!(lines.windows(2).all(|l| l[0] == l[1]), "columns only");
    let row: Vec<u32> = lines[100].iter().map(|&v| 255 - u32::from(v)).collect();
    // Module k starts at scene 32 + 8k, so at output 5.5k and covers 2.75
    // pixels: 701.25 of ink, give or take half a level on each of the up to
    // four pixels it touches. Nearest neighbour gives 510 or 765.
    for k in 0..72u32 {
        let a = (11 * k) / 2;
        let ink: u32 = row[a as usize..(a as usize + 4).min(396)].iter().sum();
        assert!((699..=703).contains(&ink), "module {k}: {ink}");
    }
    // Between modules, white: nothing dropped or doubled anywhere.
    assert_eq!(row.iter().sum::<u32>() / 72, 701);
}

#[test]
fn identity_scale_is_a_byte_exact_copy() {
    let rgb: Vec<u8> = (0..37u32 * 23 * 3)
        .map(|i| (i.wrapping_mul(2_654_435_761) >> 24) as u8)
        .collect();
    let whole = scale::Geometry {
        array: (37, 23),
        window: (0, 0, 37, 23),
    };
    assert_eq!(scale::resample::<3>(&rgb, (37, 23), whole, (37, 23)), rgb);
    let grey = rgb[..37 * 23].to_vec();
    let img = Image::gray8(37, 23, grey.clone()).unwrap();
    let lines = render(
        Some(&img),
        &Render::new(PixelFormat::Raw8(Bayer::Rggb), 37, 23),
    );
    assert_eq!(flatten(&lines), grey);
    // A window of a larger array, scaled 1:1, is a byte-exact crop.
    let crop = scale::Geometry {
        array: (37, 23),
        window: (5, 3, 20, 10),
    };
    let out = scale::resample::<1>(&grey, (37, 23), crop, (20, 10));
    for y in 0..10 {
        assert_eq!(out[y * 20..][..20], grey[(y + 3) * 37 + 5..][..20]);
    }
}
