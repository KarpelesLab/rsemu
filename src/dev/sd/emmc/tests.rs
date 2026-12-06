//! `mmc.emmc`: identification, `EXT_CSD`, `SWITCH`, partitions, transfers.

use super::*;
use crate::core::props::Value;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::dev::sd::card::{Data, Phase, Reply, SWITCH_ERROR};
use alloc::vec;
use alloc::vec::Vec;

const MIB8: u64 = 8 * 1024 * 1024;

fn emmc() -> EmmcDevice {
    EmmcDevice::new(&Props::new().with("size", Value::Size(MIB8))).expect("an eMMC")
}

fn short(reply: Reply) -> (u8, u32) {
    match reply {
        Reply::Short { index, value, .. } => (index, value),
        other => panic!("expected a short response, got {other:?}"),
    }
}

fn long(reply: Reply) -> [u32; 4] {
    match reply {
        Reply::Long(words) => words,
        other => panic!("expected a long response, got {other:?}"),
    }
}

/// CMD0, CMD1 with a sector-mode window, CMD2, CMD3 with RCA 2, CMD7.
fn bring_up(card: &SdCard) {
    assert_eq!(card.command(0, 0), Reply::None);
    let (index, ocr) = short(card.command(1, 0x40ff_8080));
    assert_eq!(index, 0x3f, "R3 carries no index");
    assert_ne!(ocr & (1 << 31), 0, "power-up done");
    long(card.command(2, 0));
    assert_eq!(card.phase(), Phase::Identification);
    short(card.command(3, 2 << 16));
    assert_eq!(card.rca(), 2, "the host gave the address");
    short(card.command(7, 2 << 16));
    assert_eq!(card.phase(), Phase::Transfer);
}

fn read_block(card: &SdCard, index: u8, arg: u32, n: usize) -> Vec<u8> {
    short(card.command(index, arg));
    let mut out = vec![0u8; n];
    assert_eq!(card.read_data(&mut out), Data::Moved);
    out
}

fn switch(card: &SdCard, index: u8, value: u8) -> u32 {
    short(card.command(
        6,
        (0b11 << 24) | (u32::from(index) << 16) | (u32::from(value) << 8),
    ));
    short(card.command(13, 2 << 16)).1
}

#[test]
fn identification_answers_as_an_emmc() {
    let d = emmc();
    let card = d.card();
    assert!(card.is_mmc());
    // A zero window asks without starting: not ready, still idle.
    let (_, ocr) = short(card.command(1, 0));
    assert_eq!(ocr & (1 << 31), 0);
    assert_eq!(ocr & 0x00ff_8080, 0x00ff_8080, "2.7-3.6 V and 1.70-1.95 V");
    assert_eq!(ocr & (0b11 << 29), 0, "byte mode: 8 MiB is below 2 GB");
    // An SD card's handshake is not an eMMC's.
    assert_eq!(card.command(55, 0), Reply::None);
    bring_up(card);
    // The CID's CBX and its six-character name; the CSD's structure.
    assert_eq!(
        card.command(10, 2 << 16),
        Reply::None,
        "CMD10 is not answered outside stand-by"
    );
    assert_eq!(card.command(7, 0), Reply::None, "deselected");
    let cid = long(card.command(10, 2 << 16));
    assert_eq!((cid[0] >> 16) & 0x3, 0b01, "CBX: BGA");
    assert_eq!(cid[0] >> 24, 0x15, "MID");
    let csd = long(card.command(9, 2 << 16));
    assert_eq!(csd[0] >> 30, 3, "CSD_STRUCTURE: in EXT_CSD");
    assert_eq!((csd[1] >> 16) & 0xf, 9, "READ_BL_LEN");
}

#[test]
fn a_large_part_is_sector_addressed() {
    let d = EmmcDevice::new(
        &Props::new()
            .with("size", Value::Size(MIB8))
            .with("sector-mode", Value::Bool(true)),
    )
    .unwrap();
    let (_, ocr) = short(d.card().command(1, 0x40ff_8080));
    assert_eq!(ocr & (0b11 << 29), 0b10 << 29, "access mode 10b");
    bring_up(d.card());
    d.card().write_media(3 * 512, &[0xab; 512]).unwrap();
    assert_eq!(read_block(d.card(), 17, 3, 512), vec![0xab; 512], "block 3");
}

#[test]
fn ext_csd_reports_the_geometry_and_switch_writes_the_modes() {
    let d = emmc();
    let card = d.card();
    bring_up(card);
    let ext = read_block(card, 8, 0, 512);
    assert_eq!(
        u32::from_le_bytes([ext[212], ext[213], ext[214], ext[215]]),
        8 * 2048,
        "SEC_COUNT"
    );
    assert_eq!(ext[192], 8, "EXT_CSD_REV 5.1");
    assert_eq!(ext[226], 32, "BOOT_SIZE_MULT: 4 MiB");
    assert_eq!(ext[168], 32, "RPMB_SIZE_MULT: 4 MiB");
    assert_eq!(
        card.phase(),
        Phase::Transfer,
        "back in tran after 512 bytes"
    );

    // Four-bit bus, high speed: taken.
    assert_eq!(switch(card, 183, 1) & SWITCH_ERROR, 0);
    assert_eq!(card.bus_width(), 4);
    assert_eq!(switch(card, 185, 1) & SWITCH_ERROR, 0);
    // HS200, and a property byte: refused.
    assert_ne!(switch(card, 185, 2) & SWITCH_ERROR, 0);
    assert_ne!(switch(card, 212, 0) & SWITCH_ERROR, 0);
    let ext = read_block(card, 8, 0, 512);
    assert_eq!((ext[183], ext[185]), (1, 1));
    // CMD0 puts the bus width and the timing back.
    assert_eq!(card.command(0, 0), Reply::None);
    assert_eq!(card.ext_csd().unwrap()[183], 0);
}

#[test]
fn partition_access_selects_the_boot_partitions() {
    let d = emmc();
    let card = d.card();
    bring_up(card);
    // A block into BOOT1 (PARTITION_ACCESS 1), byte addressed.
    assert_eq!(switch(card, 179, 0x01) & SWITCH_ERROR, 0);
    short(card.command(24, 0));
    assert_eq!(card.write_data(&[0x5a; 512]), Data::Moved);
    // The user area is untouched, and BOOT1 reads it back.
    assert_eq!(read_block(card, 17, 0, 512), vec![0x5a; 512]);
    assert_eq!(switch(card, 179, 0x00) & SWITCH_ERROR, 0);
    assert_eq!(read_block(card, 17, 0, 512), vec![0; 512]);
    // A general-purpose partition is not there.
    assert_ne!(switch(card, 179, 0x04) & SWITCH_ERROR, 0);
    // Past the boot partition's end is out of range.
    assert_eq!(switch(card, 179, 0x02) & SWITCH_ERROR, 0);
    let (_, status) = short(card.command(17, 4 * 1024 * 1024));
    assert_ne!(status & (1 << 31), 0, "OUT_OF_RANGE");
}

#[test]
fn a_counted_multiple_block_write_and_read() {
    let d = emmc();
    let card = d.card();
    bring_up(card);
    short(card.command(23, 2));
    short(card.command(25, 1024));
    assert_eq!(card.write_data(&[1; 512]), Data::Moved);
    assert_eq!(card.write_data(&[2; 512]), Data::Moved);
    assert_eq!(card.phase(), Phase::Transfer, "CMD23's count ended it");
    short(card.command(23, 2));
    short(card.command(18, 1024));
    let mut two = vec![0u8; 1024];
    assert_eq!(card.read_data(&mut two), Data::Moved);
    assert_eq!(&two[..512], &[1; 512]);
    assert_eq!(&two[512..], &[2; 512]);
}

#[test]
fn the_snapshot_carries_the_modes_and_the_partitions() {
    let saved = emmc();
    bring_up(saved.card());
    switch(saved.card(), 179, 0x01);
    short(saved.card().command(24, 512));
    assert_eq!(saved.card().write_data(&[0x77; 512]), Data::Moved);
    switch(saved.card(), 183, 2);
    let mut shape = MachineShape::new();
    shape.add_device("emmc", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("emmc", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let restored = emmc();
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("emmc", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let card = restored.card();
    assert_eq!(card.phase(), Phase::Transfer);
    assert_eq!(card.bus_width(), 8);
    assert_eq!(card.ext_csd(), saved.card().ext_csd());
    assert_eq!(
        read_block(card, 17, 512, 512),
        vec![0x77; 512],
        "BOOT1 came back"
    );
}

#[test]
fn the_sizes_are_checked() {
    let p = |k: &str, v: u64| {
        Props::new()
            .with("size", Value::Size(MIB8))
            .with(k, Value::Size(v))
    };
    assert!(EmmcDevice::new(&p("boot-size", 100 * 1024)).is_err());
    assert!(EmmcDevice::new(&p("rpmb-size", 64 * 1024 * 1024)).is_err());
    assert!(
        EmmcDevice::new(&Props::new()).is_err(),
        "a size is required"
    );
}
