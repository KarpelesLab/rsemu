use super::*;
use crate::core::props::{Link, Value};
use crate::core::space::RegionKind;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use alloc::vec;
use alloc::vec::Vec;

const SIZE: u64 = 0x1000;

fn props() -> Props {
    Props::new()
        .with("rom", Value::Link(Link::new("kick").unwrap()))
        .with("ram", Value::Link(Link::new("chipram").unwrap()))
        .with("size", Value::Size(SIZE))
}

/// A decoder with a ROM whose first bytes are a recognisable pattern and a
/// blank RAM behind it.
fn gary() -> Gary {
    let g = Gary::new(&props()).unwrap();
    let mut image = vec![0u8; SIZE as usize];
    image[..4].copy_from_slice(&[0xde, 0xad, 0xbe, 0xef]);
    let rom: RegionRef = Arc::new(Region::rom(
        "kick",
        Arc::new(RomStore::new(image)),
        RomWrite::Ignore,
    ));
    let ram: RegionRef = Arc::new(Region::ram("chipram", Arc::new(RamStore::new(SIZE))));
    g.attach(Side::Rom, &rom, 24).unwrap();
    g.attach(Side::Ram, &ram, 24).unwrap();
    g
}

fn peek(g: &Gary, offset: u64) -> [u8; 4] {
    let mut bytes = [0u8; 4];
    g.overlay
        .read(offset, &mut bytes, MemAttrs::DEFAULT)
        .unwrap();
    bytes
}

fn drive(g: &Gary, level: Level) {
    let src = WireId::new(7);
    let pin = g.sink(OVL_PIN, &[src]).expect("an `ovl` input");
    pin.sink.set_level(src, pin.line, level);
}

#[test]
fn out_of_reset_the_rom_answers() {
    let g = gary();
    assert!(g.overlaid());
    assert_eq!(peek(&g, 0), [0xde, 0xad, 0xbe, 0xef]);
}

#[test]
fn a_low_ovl_puts_the_ram_there_and_a_high_one_takes_it_away() {
    let g = gary();
    drive(&g, Level::Low);
    assert!(!g.overlaid());
    assert_eq!(peek(&g, 0), [0; 4]);
    g.overlay
        .write(0, &[1, 2, 3, 4], MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(peek(&g, 0), [1, 2, 3, 4]);

    drive(&g, Level::High);
    assert_eq!(peek(&g, 0), [0xde, 0xad, 0xbe, 0xef]);
    drive(&g, Level::Low);
    assert_eq!(peek(&g, 0), [1, 2, 3, 4], "nothing was copied or lost");
}

#[test]
fn a_write_while_overlaid_goes_to_the_rom_and_is_dropped() {
    let g = gary();
    g.overlay
        .write(0, &[9, 9, 9, 9], MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(peek(&g, 0), [0xde, 0xad, 0xbe, 0xef]);
    drive(&g, Level::Low);
    assert_eq!(peek(&g, 0), [0; 4], "and did not reach the RAM");
}

#[test]
fn a_reset_brings_the_overlay_back() {
    let g = gary();
    drive(&g, Level::Low);
    Device::reset(&g, ResetKind::Warm);
    assert!(g.overlaid());
}

#[test]
fn an_unbound_decoder_faults_rather_than_answering_with_nothing() {
    let g = Gary::new(&props()).unwrap();
    let mut b = [0u8; 1];
    assert!(g.overlay.read(0, &mut b, MemAttrs::DEFAULT).is_err());
}

#[test]
fn a_ram_shorter_than_the_window_is_refused() {
    let g = Gary::new(&props()).unwrap();
    let short: RegionRef = Arc::new(Region::ram("short", Arc::new(RamStore::new(SIZE - 1))));
    assert!(g.attach(Side::Ram, &short, 24).is_err());
}

/// A ROM of `len` bytes whose every longword is its own offset, so a read
/// says which ROM byte answered.
fn numbered_rom(len: u64) -> RegionRef {
    let mut image = vec![0u8; len as usize];
    for (i, chunk) in image.chunks_mut(4).enumerate() {
        chunk.copy_from_slice(&((i * 4) as u32).to_be_bytes());
    }
    Arc::new(Region::rom(
        "kick",
        Arc::new(RomStore::new(image)),
        RomWrite::Ignore,
    ))
}

fn sized(size: u64) -> Gary {
    Gary::new(&props().with("size", Value::Size(size))).unwrap()
}

#[test]
fn a_256k_rom_repeats_through_a_512k_window() {
    // Kickstart 1.x on a stock A500: the build that used to fail.
    const K: u64 = 1024;
    let g = sized(512 * K);
    g.attach(Side::Rom, &numbered_rom(256 * K), 24).unwrap();
    let ram: RegionRef = Arc::new(Region::ram("chipram", Arc::new(RamStore::new(512 * K))));
    g.attach(Side::Ram, &ram, 24).unwrap();

    assert_eq!(peek(&g, 0x00_0004), 4u32.to_be_bytes(), "the reset PC");
    assert_eq!(
        peek(&g, 0x04_0004),
        4u32.to_be_bytes(),
        "A18 is not decoded by a 256 KiB part: the same byte at $040004"
    );
    assert_eq!(
        peek(&g, 0x07_fffc),
        0x3_fffcu32.to_be_bytes(),
        "the last word"
    );
    // And a longword read straddling the two copies wraps, as the pins do.
    let mut pair = [0u8; 8];
    g.overlay
        .read(0x03_fffc, &mut pair, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(pair, [0, 3, 0xff, 0xfc, 0, 0, 0, 0]);
}

#[test]
fn a_512k_rom_fills_the_window_once() {
    const K: u64 = 1024;
    let g = sized(512 * K);
    g.attach(Side::Rom, &numbered_rom(512 * K), 24).unwrap();
    assert_eq!(peek(&g, 0x04_0004), 0x4_0004u32.to_be_bytes());
}

#[test]
fn past_the_rom_select_a_1m_window_floats_while_overlaid() {
    // A 1 MiB chip-RAM board: the ROM's select stops at $07FFFF, and RAM is
    // not selected until `OVL` drops.
    const K: u64 = 1024;
    let g = sized(1024 * K);
    g.attach(Side::Rom, &numbered_rom(512 * K), 24).unwrap();
    let ram: RegionRef = Arc::new(Region::ram("chipram", Arc::new(RamStore::new(1024 * K))));
    g.attach(Side::Ram, &ram, 24).unwrap();
    assert_eq!(peek(&g, 0x07_fffc), 0x7_fffcu32.to_be_bytes());
    assert_eq!(peek(&g, 0x08_0000), [0; 4], "nothing drives the bus");
    g.overlay
        .write(0x08_0000, &[1, 2, 3, 4], MemAttrs::DEFAULT)
        .unwrap();
    drive(&g, Level::Low);
    assert_eq!(
        peek(&g, 0x08_0000),
        [0; 4],
        "and a store there reached no RAM"
    );
}

#[test]
fn a_rom_that_cannot_repeat_evenly_is_refused() {
    const K: u64 = 1024;
    let g = sized(512 * K);
    assert!(g.attach(Side::Rom, &numbered_rom(300 * K), 24).is_err());
    assert!(g.attach(Side::Rom, &numbered_rom(1024 * K), 24).is_err());
}

#[test]
fn the_properties_are_checked() {
    assert_eq!(Gary::new(&props()).unwrap().len(), SIZE);
    assert!(Gary::new(&props().with("size", Value::Size(0))).is_err());
    assert!(Gary::new(&props().with("cia", Value::from(1u64))).is_err());
    let no_ram = Props::new()
        .with("rom", Value::Link(Link::new("kick").unwrap()))
        .with("size", Value::Size(SIZE));
    assert!(Gary::new(&no_ram).is_err());
}

#[test]
fn the_region_and_the_pin_are_what_the_schema_says() {
    let g = gary();
    let schema = schema();
    assert!(schema.port_named(OVL_PIN).is_some());
    assert!(g.sink(OVL_PIN, &[WireId::new(1)]).is_some());
    assert!(g.sink("led", &[WireId::new(1)]).is_none());
    assert!(g.region("").is_some());
    assert!(g.region(OVERLAY_REGION).is_some());
    assert!(g.region("cia").is_none());
}

fn snapshot(g: &Gary) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("gary", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("gary", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(g, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = gary();
    drive(&saved, Level::Low);
    let bytes = snapshot(&saved);

    let restored = gary();
    assert!(restored.overlaid());
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gary", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    assert_eq!(
        snapshot(&restored),
        bytes,
        "identical state after a round trip"
    );
    assert!(!restored.overlaid(), "the overlay came back cleared");
}

// -- bank 6 and the extended-ROM window ---------------------------------

use crate::core::value::Width;

const K: u64 = 1024;
const BANK6: u64 = 0xC0_0000;
const EXT: u64 = 0xE0_0000;

/// A decoder with `custom` named and `extra` properties, its register file
/// a 512-byte stand-in whose every word is its own offset, and its two
/// new regions placed where the board places them in a 24-bit space.
fn board(extra: Props) -> (Gary, AddressSpace) {
    let mut p = props().with("custom", Value::Link(Link::new("custom").unwrap()));
    for (name, value) in extra.iter() {
        p = p.with(name, value.clone());
    }
    let g = Gary::new(&p).unwrap();
    let mut regs = vec![0u8; RGA_SPAN as usize];
    for (i, word) in regs.chunks_mut(2).enumerate() {
        word.copy_from_slice(&((i * 2) as u16).to_be_bytes());
    }
    let custom: RegionRef =
        Arc::new(Region::ram("custom", Arc::new(RamStore::new(RGA_SPAN))).with_endian(Endian::Big));
    if let RegionKind::Ram(store) = custom.kind() {
        store.write_at(0, &regs).unwrap();
    }
    g.attach_custom(&custom, 24).unwrap();
    let space = AddressSpace::new("mem", 24).with_unassigned(UnassignedPolicy::OPEN_BUS);
    space
        .topology()
        .map(g.region(BANK6_REGION).unwrap(), BANK6)
        .unwrap();
    space
        .topology()
        .map(g.region(EXT_REGION).unwrap(), EXT)
        .unwrap();
    (g, space)
}

fn word(space: &AddressSpace, addr: u64) -> u64 {
    space.read(addr, Width::U16, MemAttrs::DEFAULT).unwrap()
}

#[test]
fn with_no_card_bank_6_is_the_register_file_every_512_bytes() {
    let (g, space) = board(Props::new());
    assert_eq!(g.slow_ram(), 0);
    for base in [
        BANK6,
        BANK6 + 0x200,
        BANK6 + 0x7_FE00,
        BANK6 + BANK6_LEN - 0x200,
    ] {
        assert_eq!(word(&space, base + 0x09A), 0x09A, "{base:#x}");
        assert_eq!(word(&space, base + 0x1FE), 0x1FE, "{base:#x}");
    }
    // A store lands in the register file, seen through every repeat.
    space
        .write(BANK6 + 0x10_0010, Width::U16, 0xBEEF, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(word(&space, BANK6 + 0x010), 0xBEEF);
    // A byte keeps its half, big-endian.
    assert_eq!(
        space.read(BANK6 + 0x011, Width::U8, MemAttrs::DEFAULT),
        Ok(0xEF)
    );
    // Past the bank, nothing.
    assert_eq!(word(&space, BANK6 + BANK6_LEN), 0);
}

#[test]
fn an_a501_answers_the_first_512k_and_the_registers_the_rest() {
    let (g, space) = board(Props::new().with("slow-ram", Value::Size(512 * K)));
    assert_eq!(g.slow_ram(), 512 * K);
    for addr in [BANK6, BANK6 + 0x09A, BANK6 + ERAM_LEN - 4] {
        space
            .write(addr, Width::U32, 0x1234_5678, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(
            space.read(addr, Width::U32, MemAttrs::DEFAULT),
            Ok(0x1234_5678),
            "{addr:#x}"
        );
        assert_eq!(space.read(addr, Width::U8, MemAttrs::DEFAULT), Ok(0x12));
    }
    assert_eq!(
        word(&space, BANK6 + ERAM_LEN + 0x09A),
        0x09A,
        "the registers"
    );
    assert_eq!(
        word(&space, BANK6 + 0x09A + 2),
        0x5678,
        "and not under the card"
    );
}

#[test]
fn slow_ram_is_512k_or_none() {
    for bad in [256 * K, 1024 * K, 1536 * K] {
        assert!(Gary::new(&props().with("slow-ram", Value::Size(bad))).is_err());
    }
    assert!(Gary::new(&props().with("slow-ram", Value::Size(0))).is_ok());
}

#[test]
fn without_custom_the_register_part_of_bank_6_floats() {
    let g = Gary::new(&props()).unwrap();
    let space = AddressSpace::new("mem", 24).with_unassigned(UnassignedPolicy::OPEN_BUS);
    space
        .topology()
        .map(g.region(BANK6_REGION).unwrap(), BANK6)
        .unwrap();
    space
        .write(BANK6, Width::U16, 0x1234, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(word(&space, BANK6), 0);
}

#[test]
fn an_empty_ext_slot_is_no_rom_and_a_filled_one_repeats_through_the_window() {
    let (_, space) = board(Props::new().with("ext", Media::new("ext", &[][..])));
    assert_eq!(word(&space, EXT), 0, "floats");
    space
        .write(EXT, Width::U16, 0x1234, MemAttrs::DEFAULT)
        .unwrap();
    assert_eq!(word(&space, EXT), 0, "and keeps nothing");

    let mut image = vec![0u8; (256 * K) as usize];
    image[..4].copy_from_slice(&[0x11, 0x14, 0x4E, 0xF9]);
    let (_, space) = board(Props::new().with("ext", Media::new("ext", image)));
    assert_eq!(word(&space, EXT), 0x1114);
    assert_eq!(
        word(&space, EXT + 256 * K),
        0x1114,
        "a 256 KiB part repeats"
    );
    space.write(EXT, Width::U16, 0, MemAttrs::DEFAULT).unwrap();
    assert_eq!(word(&space, EXT), 0x1114, "a write is dropped");
}

#[test]
fn an_ext_image_that_cannot_repeat_evenly_is_refused() {
    for len in [300 * K, 1024 * K] {
        let image = vec![0u8; len as usize];
        assert!(Gary::new(&props().with("ext", Media::new("ext", image))).is_err());
    }
}

#[test]
fn a_cold_reset_clears_the_card_and_a_warm_one_does_not() {
    let (g, space) = board(Props::new().with("slow-ram", Value::Size(512 * K)));
    space
        .write(BANK6, Width::U16, 0xCAFE, MemAttrs::DEFAULT)
        .unwrap();
    Device::reset(&g, ResetKind::Warm);
    assert_eq!(word(&space, BANK6), 0xCAFE);
    Device::reset(&g, ResetKind::Cold);
    assert_eq!(word(&space, BANK6), 0);
}

#[test]
fn a_snapshot_carries_the_card_and_refuses_another_size() {
    let (saved, space) = board(Props::new().with("slow-ram", Value::Size(512 * K)));
    space
        .write(BANK6 + 0x100, Width::U32, 0xDEAD_BEEF, MemAttrs::DEFAULT)
        .unwrap();
    drive(&saved, Level::Low);
    let bytes = snapshot(&saved);

    let (restored, space) = board(Props::new().with("slow-ram", Value::Size(512 * K)));
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("gary", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(
        snapshot(&restored),
        bytes,
        "identical state after a round trip"
    );
    assert_eq!(
        space.read(BANK6 + 0x100, Width::U32, MemAttrs::DEFAULT),
        Ok(0xDEAD_BEEF)
    );

    let (stock, _) = board(Props::new());
    let chunk = reader
        .load("gary", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&stock, &mut chunk.reader()).is_err());
}

#[test]
fn the_new_regions_and_properties_are_in_the_schema() {
    let schema = schema();
    for name in ["custom", "slow-ram", "ext"] {
        assert!(schema.props.iter().any(|p| p.name == name), "{name}");
    }
    let (g, _) = board(Props::new());
    assert_eq!(g.region(BANK6_REGION).unwrap().len(), BANK6_LEN);
    assert_eq!(g.region(EXT_REGION).unwrap().len(), EXT_WINDOW);
}
