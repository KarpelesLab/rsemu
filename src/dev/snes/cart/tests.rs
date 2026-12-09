use super::*;

fn read(cart: &SnesCart, addr: u32) -> MemResult<u8> {
    let mut b = [0u8];
    cart.bus
        .read(u64::from(addr), &mut b, MemAttrs::DEFAULT)
        .map(|()| b[0])
}

fn write(cart: &SnesCart, addr: u32, v: u8) -> MemResult {
    cart.bus.write(u64::from(addr), &[v], MemAttrs::DEFAULT)
}

fn marked(map: MapMode, len: usize, cart_type: u8, sram: u8) -> Vec<u8> {
    let mut rom = test_image(map, len, cart_type, sram);
    // A marker every 32 KiB, away from the header.
    for (i, chunk) in rom.chunks_mut(0x8000).enumerate() {
        chunk[0x100] = i as u8;
    }
    rom
}

#[test]
fn the_header_picks_the_map() {
    for map in [MapMode::LoRom, MapMode::HiRom] {
        let image = Image::parse(&test_image(map, 0x10_0000, 0, 0), None).unwrap();
        assert_eq!(image.header().map, map);
        assert!(image.header().checksum_ok);
        assert_eq!(image.header().title, "RSEMU TEST CART");
    }
    let image = Image::parse(&test_image(MapMode::ExHiRom, 0x60_0000, 0, 0), None).unwrap();
    assert_eq!(image.header().map, MapMode::ExHiRom);
}

#[test]
fn a_copier_header_is_stripped() {
    let mut bytes = vec![0xAA; 512];
    bytes.extend(test_image(MapMode::HiRom, 0x8_0000, 0, 0));
    let image = Image::parse(&bytes, None).unwrap();
    assert_eq!(image.rom().len(), 0x8_0000);
    assert_eq!(image.header().map, MapMode::HiRom);
}

#[test]
fn lorom_banks_are_32k_at_the_top_of_each_bank() {
    let cart = SnesCart::new(Image::parse(&marked(MapMode::LoRom, 0x8_0000, 0, 0), None).unwrap());
    assert_eq!(read(&cart, 0x00_8100).unwrap(), 0);
    assert_eq!(read(&cart, 0x01_8100).unwrap(), 1);
    assert_eq!(read(&cart, 0x0F_8100).unwrap(), 15);
    // $80+ is the same ROM (the FastROM half), and 512 KiB mirrors.
    assert_eq!(read(&cart, 0x81_8100).unwrap(), 1);
    assert_eq!(read(&cart, 0x10_8100).unwrap(), 0);
    // The lower half of a system bank is not the cartridge's.
    assert_eq!(read(&cart, 0x00_6000), Err(BusError::Unassigned));
}

#[test]
fn lorom_sram_answers_at_70_and_survives_a_warm_reset() {
    let cart = SnesCart::new(Image::parse(&marked(MapMode::LoRom, 0x8_0000, 2, 3), None).unwrap());
    assert_eq!(cart.image().header().sram_len, 8 * 1024);
    write(&cart, 0x70_0000, 0x5A).unwrap();
    assert_eq!(read(&cart, 0x70_0000).unwrap(), 0x5A);
    // 8 KiB mirrors through the bank.
    assert_eq!(read(&cart, 0x70_2000).unwrap(), 0x5A);
    assert_eq!(read(&cart, 0xF0_0000).unwrap(), 0x5A);
    Device::reset(&cart, ResetKind::Cold);
    assert_eq!(read(&cart, 0x70_0000).unwrap(), 0x5A, "battery-backed");
}

#[test]
fn lorom_decodes_banks_fe_and_ff_which_are_not_work_ram() {
    // nocash, *fullsnes*, "SNES Cart LoROM Mapping", ROM area and SRAM area
    // of an SHVC-1A3B-20: "00-7D,80-FF:8000-FFFF" and
    // "70-7D,F0-FF:0000-7FFF". Work RAM occupies $7E and $7F only; their
    // mirrors in the upper half of the map, $FE and $FF, belong to the
    // cartridge like every other bank from $80 up.
    let cart = SnesCart::new(Image::parse(&marked(MapMode::LoRom, 0x40_0000, 2, 3), None).unwrap());
    assert_eq!(read(&cart, 0xFD_8100).unwrap(), 0x7D);
    assert_eq!(read(&cart, 0xFE_8100).unwrap(), 0x7E);
    assert_eq!(read(&cart, 0xFF_8100).unwrap(), 0x7F);
    write(&cart, 0xFE_0000, 0x5A).unwrap();
    assert_eq!(read(&cart, 0xFF_0000).unwrap(), 0x5A, "8 KiB mirrors");
    assert_eq!(read(&cart, 0x70_0000).unwrap(), 0x5A);
    // $7E and $7F themselves are the console's, never the cartridge's.
    assert_eq!(read(&cart, 0x7E_8100), Err(BusError::Unassigned));
    assert_eq!(read(&cart, 0x7F_0000), Err(BusError::Unassigned));
}

#[test]
fn hirom_maps_64k_banks_and_sram_at_6000() {
    let cart = SnesCart::new(Image::parse(&marked(MapMode::HiRom, 0x10_0000, 1, 1), None).unwrap());
    // Bank $C1 is ROM $10000, whose second 32 KiB chunk is marker 3.
    assert_eq!(read(&cart, 0xC1_8100).unwrap(), 3);
    assert_eq!(read(&cart, 0xC1_0100).unwrap(), 2);
    assert_eq!(read(&cart, 0x41_0100).unwrap(), 2);
    // The upper halves again in the system banks.
    assert_eq!(read(&cart, 0x01_8100).unwrap(), 3);
    assert_eq!(read(&cart, 0x01_0100), Err(BusError::Unassigned));
    write(&cart, 0x30_6000, 0x42).unwrap();
    assert_eq!(read(&cart, 0xB0_6000).unwrap(), 0x42);
    Device::reset(&cart, ResetKind::Cold);
    assert_eq!(read(&cart, 0x30_6000).unwrap(), 0, "no battery: cleared");
}

#[test]
fn exhirom_puts_the_first_4m_at_c0() {
    let cart =
        SnesCart::new(Image::parse(&marked(MapMode::ExHiRom, 0x60_0000, 0, 0), None).unwrap());
    assert_eq!(read(&cart, 0xC0_0100).unwrap(), 0);
    // $40 is ROM $400000: chunk 128.
    assert_eq!(read(&cart, 0x40_0100).unwrap(), 128);
}

#[test]
fn mirroring_follows_the_chip_split() {
    let len = 3 << 20;
    assert_eq!(mirror(0x10_0000, len), 0x10_0000);
    assert_eq!(mirror(0x20_0000, len), 0x20_0000);
    assert_eq!(mirror(0x30_0000, len), 0x20_0000, "the 1 MiB part twice");
    assert_eq!(mirror(0x40_0000, len), 0);
    assert_eq!(mirror(0x1234, 0x8000), 0x1234);
    assert_eq!(mirror(0x9234, 0x8000), 0x1234);
}

#[test]
fn sram_survives_a_snapshot() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
    let image = Image::parse(&marked(MapMode::LoRom, 0x8_0000, 2, 1), None).unwrap();
    let saved = SnesCart::new(image.clone());
    write(&saved, 0x70_0123, 0x77).unwrap();
    let mut shape = MachineShape::new();
    shape.add_device("cart", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("cart", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = SnesCart::new(image);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("cart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert_eq!(read(&restored, 0x70_0123).unwrap(), 0x77);
}

#[test]
fn a_forced_map_wins() {
    let image = Image::parse(
        &test_image(MapMode::LoRom, 0x10_0000, 0, 0),
        Some(MapMode::HiRom),
    )
    .unwrap();
    assert_eq!(image.header().map, MapMode::HiRom);
    assert_eq!(MapMode::HiRom.name(), "hirom");
}

#[test]
fn battery_sram_is_published_for_a_front_end_and_plain_sram_is_not() {
    // Type 2 is ROM+RAM+battery: the SRAM is the player's save.
    let cart = SnesCart::new(Image::parse(&marked(MapMode::LoRom, 0x8_0000, 2, 1), None).unwrap());
    let export = Device::export(&cart, ExportId::BATTERY_RAM).expect("a battery save");
    let ram = BatteryRam::from_export(&export).expect("carries a BatteryRam");
    assert_eq!(ram.len(), 2 * 1024);
    write(&cart, 0x70_0005, 0x3C).unwrap();
    assert_eq!(ram.read().unwrap()[5], 0x3C, "the cells the guest wrote");
    let mut image = vec![0u8; 2 * 1024];
    image[0x123] = 0xC3;
    ram.write(&image).unwrap();
    assert_eq!(
        read(&cart, 0x70_0123).unwrap(),
        0xC3,
        "and the guest sees a written save"
    );
    assert!(Device::export(&cart, ExportId::ENTROPY_METER).is_none());

    // Type 1 is ROM+RAM with no battery: a power cycle clears it, so it is no
    // save and nothing is published.
    let plain = SnesCart::new(Image::parse(&marked(MapMode::LoRom, 0x8_0000, 1, 1), None).unwrap());
    assert!(Device::export(&plain, ExportId::BATTERY_RAM).is_none());
    // Nor for a cartridge with no RAM at all.
    let bare = SnesCart::new(Image::parse(&marked(MapMode::LoRom, 0x8_0000, 0, 0), None).unwrap());
    assert!(Device::export(&bare, ExportId::BATTERY_RAM).is_none());
}
