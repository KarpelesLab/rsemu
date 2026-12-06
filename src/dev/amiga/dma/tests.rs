use super::*;
use crate::core::space::{RamStore, Region};

fn with_ram(len: u64) -> ChipDma {
    let dma = ChipDma::new();
    let space = AddressSpace::new("chip", 24);
    let ram = Arc::new(Region::ram("chip", Arc::new(RamStore::new(len))));
    space.topology().map(ram, 0).unwrap();
    dma.attach_ram(Arc::new(space), len);
    dma
}

#[test]
fn a_channel_needs_its_own_bit_and_the_master() {
    let dma = with_ram(0x8_0000);
    dma.set_dmacon(DmaChannel::AUD2.0);
    assert!(!dma.enabled(DmaChannel::AUD2), "no DMAEN");
    dma.set_dmacon(DMAEN | DmaChannel::AUD2.0);
    assert!(dma.enabled(DmaChannel::AUD2));
    assert!(!dma.enabled(DmaChannel::AUD1));
    assert_eq!(DmaChannel::audio(2), DmaChannel::AUD2);
}

#[test]
fn audio_restarts_from_its_location_and_walks_by_words() {
    let dma = with_ram(0x8_0000);
    dma.poke(dma.space().as_deref(), 0x1000, 0x1234);
    dma.poke(dma.space().as_deref(), 0x1002, 0xabcd);
    dma.set_audio_location(1, true, 0x0000);
    dma.set_audio_location(1, false, 0x1000);
    dma.audio_restart(1);

    assert_eq!(dma.audio_fetch(1), None, "disabled: no word");
    assert_eq!(dma.audio_pointer(1), 0x1000, "and no advance");

    dma.set_dmacon(DMAEN | DmaChannel::AUD1.0);
    assert_eq!(dma.audio_fetch(1), Some(0x1234));
    assert_eq!(dma.audio_fetch(1), Some(0xabcd));
    assert_eq!(dma.audio_pointer(1), 0x1004);
    dma.audio_restart(1);
    assert_eq!(dma.audio_fetch(1), Some(0x1234));
    assert_eq!(dma.refused(), 1);
}

#[test]
fn the_disk_reads_and_stores_through_one_pointer() {
    let dma = with_ram(0x8_0000);
    dma.set_disk_pointer(false, 0x2000);
    dma.set_dmacon(DMAEN | DmaChannel::DISK.0);
    assert!(dma.disk_store(0x4489));
    assert!(dma.disk_store(0x2aaa));
    assert_eq!(dma.disk_pointer(), 0x2004);
    dma.set_disk_pointer(false, 0x2000);
    assert_eq!(dma.disk_fetch(), Some(0x4489));
    assert_eq!(dma.disk_fetch(), Some(0x2aaa));
}

#[test]
fn addresses_wrap_at_the_chip_ram_size_and_ignore_the_low_bit() {
    let dma = with_ram(0x8_0000);
    assert_eq!(dma.address_mask(), 0x7_fffe);
    dma.poke(dma.space().as_deref(), 0x10, 0x5555);
    assert_eq!(dma.peek(dma.space().as_deref(), 0x8_0011), 0x5555);
    assert_eq!(dma.faults(), 0);
}

#[test]
fn the_beam_round_trips_through_its_packing() {
    let dma = ChipDma::new();
    let at = BeamPosition {
        tick: 99,
        field: 3,
        vpos: 312,
        hpos: 227,
        lof: true,
    };
    dma.set_beam(at);
    assert_eq!(dma.beam(), at);
}

#[test]
fn a_pointer_pair_is_two_halves_of_one_long() {
    assert_eq!(merge_half(0x0001_2345, true, 0x0007), 0x0007_2345);
    assert_eq!(merge_half(0x0007_2345, false, 0xfffe), 0x0007_fffe);
}
