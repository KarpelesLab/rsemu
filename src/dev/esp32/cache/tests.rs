use super::*;
use crate::bus::spi::{Format, SpiSlave};
use crate::dev::esp32::testutil::snapshot_round_trip;

/// A memory part: just an array on the bus.
#[derive(Debug)]
struct Part(Arc<RamStore>, bool);

impl SpiSlave for Part {
    fn format(&self) -> Format {
        Format::default()
    }
    fn select(&self, _selected: bool) {}
    fn transfer(&self, _mosi: u32) -> u32 {
        0
    }
    fn memory(&self) -> Option<crate::bus::spi::MemoryArray> {
        Some(crate::bus::spi::MemoryArray {
            store: Arc::clone(&self.0),
            writable: self.1,
        })
    }
}

fn rig(chip: Chip) -> (Cache, Arc<RamStore>, Arc<RamStore>) {
    let bus = Arc::new(SpiBus::new());
    let flash = Arc::new(RamStore::new(0x40_0000));
    let psram = Arc::new(RamStore::new(0x40_0000));
    bus.attach(ChipSelect(0), Arc::new(Part(Arc::clone(&flash), false)))
        .unwrap();
    bus.attach(ChipSelect(1), Arc::new(Part(Arc::clone(&psram), true)))
        .unwrap();
    let c = Cache::with_bus(chip, bus, Vec::new());
    (c, flash, psram)
}

fn rd(c: &Cache, region: &str, off: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
    let r = c.region(region).unwrap();
    let ops = match r.kind() {
        crate::core::space::RegionKind::Io(ops) => Arc::clone(ops),
        _ => unreachable!(),
    };
    let mut b = [0u8; 4];
    ops.read(off, &mut b, attrs)?;
    Ok(u32::from_le_bytes(b))
}

#[test]
fn the_esp32_maps_flash_pages_per_cpu_and_refuses_invalid_ones() {
    let (c, flash, _) = rig(Chip::Esp32);
    flash
        .write_at(0x7_2374, &0xaabb_ccddu32.to_le_bytes())
        .unwrap();
    flash.write_at(0x44_0488 - 0x40_0000, &[0; 4]).unwrap();
    // TRM Example 1: VAddr0 page 0x30 -> flash page 7.
    c.set_entry(0x30, 7);
    assert_eq!(
        rd(&c, "drom", 0x30_2374, MemAttrs::DEFAULT).unwrap(),
        0xaabb_ccdd
    );
    assert!(
        rd(&c, "drom", 0x31_0000, MemAttrs::DEFAULT).is_err(),
        "invalid"
    );
    // The instruction window: 0x400d_0000 is VAddr1 page 13, entry 77.
    c.set_entry(64 + 13, 7);
    assert_eq!(
        rd(&c, "irom", 0x400d_2374 - ESP32_IROM, MemAttrs::DEFAULT).unwrap(),
        0xaabb_ccdd
    );
    // The APP CPU uses entries 2048 up.
    let app = RequesterId(9);
    c.set_cores(Some(RequesterId(8)), Some(app));
    let app_attrs = MemAttrs::DEFAULT.with_requester(app);
    assert!(rd(&c, "drom", 0x30_2374, app_attrs).is_err());
    c.set_entry(2048 + 0x30, 7);
    assert_eq!(rd(&c, "drom", 0x30_2374, app_attrs).unwrap(), 0xaabb_ccdd);
}

#[test]
fn the_esp32_psram_is_read_write_in_32k_pages() {
    let (c, _, psram) = rig(Chip::Esp32);
    c.set_entry(1152 + 2, 0x10);
    let r = c.region("psram").unwrap();
    let crate::core::space::RegionKind::Io(ops) = r.kind() else {
        unreachable!()
    };
    ops.write(0x1_0004, &[1, 2, 3, 4], MemAttrs::DEFAULT)
        .unwrap();
    let mut b = [0u8; 4];
    psram.read_at(0x10 * 0x8000 + 4, &mut b).unwrap();
    assert_eq!(b, [1, 2, 3, 4]);
    // Flash through the cache is read-only.
    c.set_entry(0, 0);
    let d = c.region("drom").unwrap();
    let crate::core::space::RegionKind::Io(ops) = d.kind() else {
        unreachable!()
    };
    assert!(ops.write(0, &[1], MemAttrs::DEFAULT).is_err());
}

#[test]
fn the_s3_maps_flash_and_psram_through_one_table() {
    let (c, flash, psram) = rig(Chip::Esp32S3);
    flash
        .write_at(0x2_0010, &0x1234_5678u32.to_le_bytes())
        .unwrap();
    psram
        .write_at(0x3_0020, &0x9abc_def0u32.to_le_bytes())
        .unwrap();
    c.set_entry(0, 2);
    c.set_entry(5, 3 | S3_SPIRAM);
    assert_eq!(
        rd(&c, "ibus", 0x10, MemAttrs::DEFAULT).unwrap(),
        0x1234_5678
    );
    assert_eq!(
        rd(&c, "dbus", 0x10, MemAttrs::DEFAULT).unwrap(),
        0x1234_5678
    );
    assert_eq!(
        rd(&c, "dbus", 0x5_0020, MemAttrs::DEFAULT).unwrap(),
        0x9abc_def0
    );
    assert!(rd(&c, "dbus", 0x6_0000, MemAttrs::DEFAULT).is_err());
    assert_eq!(c.entry(6), Some(S3_INVALID));
}

#[test]
fn a_snapshot_round_trips() {
    let (c, _, _) = rig(Chip::Esp32);
    c.set_entry(77, 3);
    let (restored, _, _) = rig(Chip::Esp32);
    snapshot_round_trip(&c, &restored, CLASS_NAME, STATE_VERSION);
    assert_eq!(restored.entry(77), Some(3));
}
