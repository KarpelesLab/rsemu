//! Tests for the OTM8009A and NT35510, against the DCS numbering and the
//! constants ST's component drivers give.

use super::*;

use crate::bus::dsi::{ColorCoding, PixelSource};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::dev::lcd::panel::read_frame;

fn otm() -> DsiPanel {
    DsiPanel::with_ids(Variant::Otm8009a, Variant::Otm8009a.ids())
}

fn nt() -> DsiPanel {
    DsiPanel::with_ids(Variant::Nt35510, Variant::Nt35510.ids())
}

fn send(p: &DsiPanel, dt: DataType, data: &[u8]) -> Response {
    p.peripheral().packet(&Packet::new(0, dt, data.to_vec()))
}

fn dcs(p: &DsiPanel, data: &[u8]) {
    let dt = match data.len() {
        1 => DataType::DCS_SHORT_WRITE_0,
        2 => DataType::DCS_SHORT_WRITE_1,
        _ => DataType::DCS_LONG_WRITE,
    };
    assert_eq!(send(p, dt, data), Response::None);
}

fn read(p: &DsiPanel, cmd: u8) -> Response {
    send(p, DataType::DCS_READ, &[cmd])
}

fn pixel(p: &DsiPanel, x: u32, y: u32) -> [u8; 3] {
    let mut row = vec![[0u8; 3]; WIDTH as usize];
    p.panel().read_row(y, &mut row);
    row[x as usize]
}

/// FNV-1a.
fn hash(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for &b in bytes {
        h = (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn snapshot(p: &DsiPanel) -> Vec<u8> {
    let name = p.variant().class_name();
    let mut shape = MachineShape::new();
    shape.add_device("lcd", name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("lcd", name, STATE_VERSION).unwrap();
        Device::save(p, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn read_id_tells_the_two_parts_apart() {
    // `OTM8009A_ID` through RDID1, `NT35510_ID` through RDID2.
    assert_eq!(read(&otm(), dcs::RDID1), Response::Read(vec![0x40]));
    assert_eq!(read(&nt(), dcs::RDID2), Response::Read(vec![0x80]));
    assert_eq!(read(&otm(), dcs::RDID2), Response::Read(vec![0x00]));
    assert_eq!(read(&nt(), dcs::RDID1), Response::Read(vec![0x00]));
    // RDDID is all three, once the host allows three bytes back.
    let p = nt();
    assert_eq!(
        read(&p, dcs::RDDID),
        Response::Read(vec![0x00]),
        "one byte by default"
    );
    send(&p, DataType::SET_MAX_RETURN_SIZE, &[3, 0]);
    assert_eq!(read(&p, dcs::RDDID), Response::Read(vec![0x00, 0x80, 0x00]));
    // A generic read with the command as its parameter answers the same.
    assert_eq!(
        send(&p, DataType::GENERIC_READ_1, &[dcs::RDID2]),
        Response::Read(vec![0x80])
    );
    // A board can say otherwise.
    let custom = DsiPanel::new(
        Variant::Otm8009a,
        &Props::new().with("id2", crate::core::props::Value::Uint(0x12)),
    )
    .unwrap();
    assert_eq!(read(&custom, dcs::RDID2), Response::Read(vec![0x12]));
}

#[test]
fn manufacturer_registers_are_stored_behind_the_shift_and_the_page() {
    let p = otm();
    // The address shift, then "enable command 2": FF00h = 80 09 01.
    dcs(&p, &[0x00, 0x00]);
    dcs(&p, &[0xff, 0x80, 0x09, 0x01]);
    dcs(&p, &[0x00, 0x80]);
    dcs(&p, &[0xff, 0x80, 0x09]);
    assert_eq!(p.vendor_register(0xff00), Some(vec![0x80, 0x09, 0x01]));
    assert_eq!(p.vendor_register(0xff80), Some(vec![0x80, 0x09]));
    dcs(&p, &[0x00, 0x80]);
    assert_eq!(read(&p, 0xff), Response::Read(vec![0x80]));

    let p = nt();
    dcs(&p, &[0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01]);
    dcs(&p, &[0xb0, 0x03, 0x03, 0x03]);
    assert_eq!(
        p.vendor_register(0xf000),
        Some(vec![0x55, 0xaa, 0x52, 0x08, 0x01])
    );
    assert_eq!(p.vendor_register(0xb000), Some(vec![3, 3, 3]));
}

#[test]
fn the_glass_is_dark_until_sleep_out_and_display_on() {
    let p = otm();
    dcs(&p, &[dcs::RAMWR, 0xff, 0x00, 0x00]);
    assert_eq!(pixel(&p, 0, 0), [0; 3], "asleep");
    assert_eq!(read(&p, dcs::RDDPM), Response::Read(vec![0x08]));
    dcs(&p, &[dcs::SLPOUT]);
    assert_eq!(pixel(&p, 0, 0), [0; 3], "display off");
    dcs(&p, &[dcs::DISPON]);
    assert_eq!(pixel(&p, 0, 0), [0xff, 0, 0]);
    assert_eq!(read(&p, dcs::RDDPM), Response::Read(vec![0x9c]));
    dcs(&p, &[dcs::INVON]);
    assert_eq!(pixel(&p, 0, 0), [0, 0xff, 0xff]);
}

#[test]
fn ramwr_fills_the_window_and_madctl_turns_it() {
    let p = otm();
    dcs(&p, &[dcs::SLPOUT]);
    dcs(&p, &[dcs::DISPON]);
    dcs(&p, &[dcs::COLMOD, 0x55]);
    // A 2 × 2 window at (10, 20): red, green, blue, white in RGB565.
    dcs(&p, &[dcs::CASET, 0, 10, 0, 11]);
    dcs(&p, &[dcs::PASET, 0, 20, 0, 21]);
    dcs(&p, &[dcs::RAMWR, 0xf8, 0x00, 0x07, 0xe0]);
    // The rest in a continuation, split across a pixel.
    dcs(&p, &[dcs::RAMWRC, 0x00]);
    dcs(&p, &[dcs::RAMWRC, 0x1f, 0xff, 0xff]);
    assert_eq!(pixel(&p, 10, 20), [0xff, 0, 0]);
    assert_eq!(pixel(&p, 11, 20), [0, 0xff, 0]);
    assert_eq!(pixel(&p, 10, 21), [0, 0, 0xff]);
    assert_eq!(pixel(&p, 11, 21), [0xff; 3]);
    // Landscape, as the drivers set it (MX | MV): logical (x, y) lands on
    // the glass at (479 - y, x).
    dcs(&p, &[dcs::MADCTL, 0x60]);
    dcs(&p, &[dcs::COLMOD, 0x77]);
    dcs(&p, &[dcs::CASET, 0x00, 0x00, 0x03, 0x1f]);
    dcs(&p, &[dcs::PASET, 0x00, 0x00, 0x01, 0xdf]);
    dcs(&p, &[dcs::RAMWR, 1, 2, 3, 4, 5, 6]);
    assert_eq!(pixel(&p, 479, 0), [1, 2, 3]);
    assert_eq!(pixel(&p, 479, 1), [4, 5, 6]);
    assert_eq!(read(&p, dcs::RDDMADCTL), Response::Read(vec![0x60]));
    // BGR swaps on the way out.
    dcs(&p, &[dcs::MADCTL, 0x68]);
    assert_eq!(pixel(&p, 479, 0), [3, 2, 1]);
}

#[test]
fn video_mode_shows_the_stream_and_bypasses_frame_memory() {
    #[derive(Debug)]
    struct Grey;
    impl PixelSource for Grey {
        fn active_size(&self) -> (u32, u32) {
            (2, 1)
        }
        fn generation(&self) -> u64 {
            5
        }
        fn read_line(&self, _y: u32, dst: &mut [[u8; 3]]) {
            dst.fill([0x13, 0x57, 0x9b]);
        }
    }
    let p = nt();
    dcs(&p, &[dcs::SLPOUT]);
    dcs(&p, &[dcs::DISPON]);
    dcs(&p, &[dcs::RAMWR, 0xff, 0xff, 0xff]);
    let before = p.panel().generation();
    p.peripheral()
        .video(Some(VideoFeed::new(Arc::new(Grey), ColorCoding::Rgb565)));
    assert!(p.panel().generation() > before);
    // RGB565 on the link: the low bits are gone and replicated back.
    assert_eq!(pixel(&p, 0, 0), [0x10, 0x55, 0x9c]);
    assert_eq!(pixel(&p, 2, 0), [0; 3], "outside the stream");
    p.peripheral().video(None);
    assert_eq!(pixel(&p, 0, 0), [0xff; 3], "frame memory again");
}

#[test]
fn tearing_effect_follows_teon_and_teoff() {
    let p = otm();
    assert!(!p.peripheral().tearing_effect());
    dcs(&p, &[dcs::TEON, 0x00]);
    assert!(p.peripheral().tearing_effect());
    assert_eq!(read(&p, 0x0e), Response::Read(vec![0x80]));
    dcs(&p, &[dcs::TEOFF]);
    assert!(!p.peripheral().tearing_effect());
}

#[test]
fn a_snapshot_round_trips_to_the_same_state_hash() {
    let p = otm();
    dcs(&p, &[0x00, 0x80]);
    dcs(&p, &[0xc4, 0x30]);
    dcs(&p, &[dcs::SLPOUT]);
    dcs(&p, &[dcs::COLMOD, 0x66]);
    dcs(&p, &[dcs::CASET, 0, 0, 0, 9]);
    dcs(&p, &[dcs::RAMWR, 0xfc, 0x80, 0x40, 0x10]);
    dcs(&p, &[dcs::TEON, 0x01]);
    send(&p, DataType::SET_MAX_RETURN_SIZE, &[2, 0]);
    let bytes = snapshot(&p);

    let restored = otm();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load(
            "lcd",
            OTM8009A_CLASS_NAME,
            STATE_VERSION,
            &Migrations::new(),
        )
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(hash(&snapshot(&restored)), hash(&bytes), "the state hash");
    assert_eq!(read_frame(&*restored.panel()), read_frame(&*p.panel()));
    assert_eq!(restored.vendor_register(0xc480), Some(vec![0x30]));
    // And they go on the same way: the half pixel completes in both.
    dcs(&p, &[dcs::RAMWRC, 0x20, 0x30]);
    dcs(&restored, &[dcs::RAMWRC, 0x20, 0x30]);
    assert_eq!(hash(&snapshot(&restored)), hash(&snapshot(&p)));
}
