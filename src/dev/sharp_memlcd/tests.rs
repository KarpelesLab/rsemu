use super::*;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::dev::lcd::panel::read_frame;

fn build(model: &str) -> MemLcd {
    MemLcd::new(&Props::new().with("model", model)).unwrap()
}

/// FNV-1a, so a picture or a snapshot is one number.
fn fnv(bytes: impl IntoIterator<Item = u8>) -> u64 {
    bytes.into_iter().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

fn frame_hash(d: &MemLcd) -> u64 {
    fnv(read_frame(&*d.panel())
        .into_iter()
        .flatten()
        .map(|[v, _, _]| v))
}

/// Send `bits` (wire order) as LSB-first bytes inside one SCS-high
/// frame, padding the last byte with dummies.
fn send_bits(d: &MemLcd, bits: &[bool]) {
    let slave = d.spi_slave();
    slave.select(true);
    for chunk in bits.chunks(8) {
        let mut byte = 0u32;
        for (i, &b) in chunk.iter().enumerate() {
            byte |= u32::from(b) << i;
        }
        slave.transfer(byte);
    }
    slave.select(false);
}

fn push(bits: &mut Vec<bool>, value: u32, n: u32) {
    for i in 0..n {
        bits.push((value >> i) & 1 != 0);
    }
}

/// A data update of `lines` (address from 1, pixels) in `layout`'s shape.
fn update(layout: &Layout, m1: bool, lines: &[(u32, Vec<bool>)]) -> Vec<bool> {
    let mut bits = Vec::new();
    push(&mut bits, 1 | (u32::from(m1) << 1), 3);
    push(&mut bits, 0, layout.addr_at - 3);
    for (i, (address, pixels)) in lines.iter().enumerate() {
        if i > 0 {
            push(&mut bits, 0, layout.addr_at);
        }
        push(&mut bits, *address, layout.addr_bits);
        push(&mut bits, 0, 16 - layout.addr_at - layout.addr_bits);
        bits.extend(pixels);
        push(&mut bits, 0, layout.line_bits - pixels.len() as u32);
    }
    push(&mut bits, 0, 16);
    bits
}

#[test]
fn a_line_write_in_bytes_reaches_the_glass() {
    let d = build("ls013b7dh03");
    assert_eq!(d.size(), (128, 128));
    let white = frame_hash(&d);
    let slave = d.spi_slave();
    // Update, line 1 (LSB first: the byte is the number), sixteen bytes
    // of pixels with only the leftmost black, then the trailer.
    slave.select(true);
    slave.transfer(0x01);
    slave.transfer(1);
    slave.transfer(0xfe);
    for _ in 1..16 {
        slave.transfer(0xff);
    }
    slave.transfer(0);
    slave.transfer(0);
    slave.select(false);
    assert_eq!(d.pixel(0, 0), Some(false));
    assert_eq!(d.pixel(1, 0), Some(true));
    assert_eq!(d.pixel(0, 1), Some(true));
    assert_ne!(frame_hash(&d), white);
    assert_eq!(read_frame(&*d.panel())[0][0], [0, 0, 0]);
}

#[test]
fn several_lines_in_one_frame_then_a_clear() {
    let d = build("ls013b7dh03");
    let layout = d.shared.layout;
    let white = frame_hash(&d);
    let stripe = |phase: usize| {
        (0..128)
            .map(|x| (x / 4 + phase).is_multiple_of(2))
            .collect()
    };
    let lines: Vec<(u32, Vec<bool>)> = (1..=128).map(|a| (a, stripe(a as usize))).collect();
    let gen0 = d.panel().generation();
    send_bits(&d, &update(&layout, false, &lines));
    assert_eq!(d.panel().generation(), gen0 + 128, "one per line");
    let drawn = frame_hash(&d);
    assert_eq!(
        d.pixel(0, 0),
        Some(false),
        "line 1 is phase 1: x 0..4 black"
    );
    assert_eq!(d.pixel(4, 0), Some(true));
    assert_eq!(d.pixel(0, 1), Some(true), "line 2 is phase 0");
    assert_eq!(
        d.pixel(127, 127),
        Some(false),
        "line 128 is phase 0: x 124.. black"
    );
    // The frame hash of the striped picture, pinned so a change in how
    // lines land is seen.
    assert_eq!(drawn, 0xfbfe_bdc5_52bd_4325, "{drawn:#x}");

    // All clear: M2, then dummies.
    let mut bits = Vec::new();
    push(&mut bits, 0b100, 3);
    push(&mut bits, 0, 13);
    send_bits(&d, &bits);
    assert_eq!(frame_hash(&d), white);
}

#[test]
fn the_ls018b7dh02_takes_nine_bit_addresses_in_its_own_header() {
    let d = build("ls018b7dh02");
    assert_eq!(d.size(), (230, 303));
    let layout = d.shared.layout;
    let black = vec![false; 230];
    send_bits(
        &d,
        &update(&layout, false, &[(303, black.clone()), (256, black)]),
    );
    assert_eq!(
        d.pixel(229, 302),
        Some(false),
        "line 303 needs the ninth bit"
    );
    assert_eq!(d.pixel(0, 255), Some(false));
    assert_eq!(d.pixel(0, 254), Some(true));
    assert_eq!(d.pixel(0, 0), Some(true));
}

#[test]
fn msb_first_words_reach_the_same_pixels() {
    let d = MemLcd::new(&Props::new().with("bit-order", "msb")).unwrap();
    let slave = d.spi_slave();
    slave.select(true);
    slave.transfer(0x80); // update, as an MSB-first controller sends it
    slave.transfer(0x80); // line 1, bit-reversed
    slave.transfer(0x7f); // leftmost pixel black
    for _ in 1..16 {
        slave.transfer(0xff);
    }
    slave.transfer(0);
    slave.transfer(0);
    slave.select(false);
    assert_eq!(d.pixel(0, 0), Some(false));
    assert_eq!(d.pixel(1, 0), Some(true));
}

#[test]
fn vcom_follows_m1_or_extcomin() {
    let d = build("ls013b7dh03");
    let mut display = Vec::new();
    push(&mut display, 0b010, 3);
    push(&mut display, 0, 13);
    send_bits(&d, &display);
    assert!(d.vcom());
    let mut off = Vec::new();
    push(&mut off, 0, 16);
    send_bits(&d, &off);
    assert_eq!(d.vcom_toggles(), 2);

    let e = MemLcd::new(&Props::new().with("extcomin", true)).unwrap();
    send_bits(&e, &display);
    assert_eq!(e.vcom_toggles(), 0, "M1 is ignored under EXTMODE high");
    let pin = e.sink(EXTCOMIN_PIN, &[]).expect("extcomin");
    pin.sink.set_level(WireId::NONE, pin.line, Level::High);
    assert_eq!(e.vcom_toggles(), 1);
    pin.sink.set_level(WireId::NONE, pin.line, Level::Low);
    // While SCS is high, the reversal waits for its fall.
    e.spi_slave().select(true);
    pin.sink.set_level(WireId::NONE, pin.line, Level::High);
    assert_eq!(e.vcom_toggles(), 1);
    e.spi_slave().select(false);
    assert_eq!(e.vcom_toggles(), 2);
}

#[test]
fn disp_low_shows_white_and_keeps_the_memory() {
    let d = build("ls013b7dh03");
    let layout = d.shared.layout;
    send_bits(&d, &update(&layout, false, &[(5, vec![false; 128])]));
    let drawn = frame_hash(&d);
    let disp = d.sink(DISP_PIN, &[]).expect("disp");
    disp.sink.set_level(WireId::NONE, disp.line, Level::Low);
    assert_eq!(read_frame(&*d.panel())[4][0], [0xff; 3]);
    assert_eq!(d.pixel(0, 4), Some(false), "still in memory");
    disp.sink.set_level(WireId::NONE, disp.line, Level::High);
    assert_eq!(frame_hash(&d), drawn);
}

#[test]
fn the_scs_pin_is_active_high_on_the_wired_link() {
    let d = build("ls013b7dh03");
    let scs = d.sink(SCS_PIN, &[]).expect("scs");
    let sck = d.sink(spi_pin::SCK_NAME, &[]).expect("sck");
    let mosi = d.sink(spi_pin::MOSI_NAME, &[]).expect("mosi");
    let layout = d.shared.layout;
    let bits = update(&layout, false, &[(2, vec![false; 128])]);
    scs.sink.set_level(WireId::NONE, scs.line, Level::Low);
    sck.sink.set_level(WireId::NONE, sck.line, Level::Low);
    scs.sink.set_level(WireId::NONE, scs.line, Level::High);
    // The pins frame words LSB-first, eight bits each, so pad to a byte.
    let mut padded = bits.clone();
    padded.resize(bits.len().div_ceil(8) * 8, false);
    for b in padded {
        mosi.sink
            .set_level(WireId::NONE, mosi.line, Level::from_bool(b));
        sck.sink.set_level(WireId::NONE, sck.line, Level::High);
        sck.sink.set_level(WireId::NONE, sck.line, Level::Low);
    }
    scs.sink.set_level(WireId::NONE, scs.line, Level::Low);
    assert_eq!(d.pixel(0, 1), Some(false));
    assert_eq!(d.pixel(0, 0), Some(true));
}

#[test]
fn a_custom_size_needs_both_sides_and_a_named_part_takes_none() {
    let d = MemLcd::new(
        &Props::new()
            .with("model", "custom")
            .with("width", 144u64)
            .with("height", 168u64),
    )
    .unwrap();
    assert_eq!(d.size(), (144, 168));
    assert!(MemLcd::new(&Props::new().with("model", "custom")).is_err());
    assert!(MemLcd::new(&Props::new().with("width", 10u64)).is_err());
    assert!(MemLcd::new(&Props::new().with("model", "ls000")).is_err());
}

fn save(d: &MemLcd) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("lcd", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("lcd", CLASS.name, CLASS.version).unwrap();
        d.save(&mut chunk).unwrap();
    }
    wr.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_mid_frame() {
    let d = build("ls018b7dh02");
    let layout = d.shared.layout;
    let bits = update(
        &layout,
        true,
        &[(7, vec![false; 230]), (9, vec![false; 230])],
    );
    // Stop part-way through the second line.
    let slave = d.spi_slave();
    slave.select(true);
    let cut = bits.len() - 16 - 120;
    for chunk in bits[..cut].chunks(8) {
        let mut byte = 0u32;
        for (i, &b) in chunk.iter().enumerate() {
            byte |= u32::from(b) << i;
        }
        slave.transfer(byte);
    }
    let bytes = save(&d);
    let back = build("ls018b7dh02");
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("lcd", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let restored = back.shared.state.lock().clone();
    assert_eq!(restored, *d.shared.state.lock());
    assert_eq!(fnv(save(&back)), fnv(bytes.iter().copied()));
    assert_eq!(frame_hash(&back), frame_hash(&d));
    assert!(back.vcom());
    assert!(
        build("ls013b7dh03")
            .load(
                &mut reader
                    .load("lcd", CLASS.name, CLASS.version, &Migrations::new())
                    .unwrap()
                    .reader()
            )
            .is_err(),
        "a different panel"
    );
}
