use super::*;
use crate::core::space::{AddressSpace, MemAttrs, RamStore, Region, RequesterId};
use crate::core::value::Width;
use crate::dev::virtio::queue::{DESC_F_NEXT, DESC_F_WRITE, Layout};
use alloc::sync::Arc;

const DESC: u64 = 0x1000;
const BUF: u64 = 0x5000;

fn guest() -> (AddressSpace, Layout) {
    let space = AddressSpace::new("mem", 64);
    space
        .topology()
        .map(Region::ram("ram", Arc::new(RamStore::new(0x1_0000))), 0)
        .unwrap();
    (
        space,
        Layout {
            size: 8,
            desc: DESC,
            avail: 0x2000,
            used: 0x3000,
            ready: true,
        },
    )
}

fn descriptor(space: &AddressSpace, index: u64, addr: u64, len: u32, flags: u16, next: u16) {
    let at = DESC + index * 16;
    for (off, width, value) in [
        (0u64, Width::U64, addr),
        (8, Width::U32, u64::from(len)),
        (12, Width::U16, u64::from(flags)),
        (14, Width::U16, u64::from(next)),
    ] {
        space
            .write(at + off, width, value, MemAttrs::DEFAULT)
            .unwrap();
    }
}

#[test]
fn the_same_seed_gives_the_same_bytes_every_run() {
    // The determinism claim, asserted rather than assumed.
    assert_eq!(stream(42, 64), stream(42, 64));
    assert_ne!(stream(42, 64), stream(43, 64));
    // And a partial word at the end is still filled.
    assert_eq!(stream(1, 13).len(), 13);
    assert_eq!(stream(1, 13)[..8], stream(1, 8)[..]);
}

#[test]
fn a_writable_chain_is_filled_and_the_length_reported() {
    let (space, layout) = guest();
    descriptor(&space, 0, BUF, 32, DESC_F_WRITE, 0);
    let q = Queue::new(layout, &space, RequesterId(1));
    let chain = q.chain(0).unwrap();
    let rng = VirtioRng::new(7);
    assert_eq!(rng.handle(0, &q, &chain), 32);
    // One request, thirty-two bytes delivered; `fill` below is not one.
    assert_eq!(rng.entropy_meter().draws(), 1);
    assert_eq!(rng.entropy_meter().delivered(), 32);
    assert_eq!(rng.entropy_meter().internal(), 0);

    let expected = stream(7, 32);
    for (i, want) in expected.iter().enumerate() {
        let got = space
            .read(BUF + i as u64, Width::U8, MemAttrs::DEBUG)
            .unwrap() as u8;
        assert_eq!(got, *want, "byte {i}");
    }
}

#[test]
fn a_chain_claiming_more_than_any_driver_wants_is_answered_short() {
    use crate::core::space::UnassignedPolicy;
    // Eight descriptors of 64 MiB each, aimed where nothing is mapped, on
    // a bus that swallows such writes. §5.4.6.2 lets the device use less
    // than the buffer, and it has to: the alternative is generating
    // whatever the guest's descriptors add up to inside one notify.
    let space = AddressSpace::new("mem", 64).with_unassigned(UnassignedPolicy::ONES);
    space
        .topology()
        .map(Region::ram("ram", Arc::new(RamStore::new(0x1_0000))), 0)
        .unwrap();
    let layout = Layout {
        size: 8,
        desc: DESC,
        avail: 0x2000,
        used: 0x3000,
        ready: true,
    };
    for i in 0..8u64 {
        let last = i == 7;
        descriptor(
            &space,
            i,
            0x1_0000_0000 + (i << 28),
            0x0400_0000,
            DESC_F_WRITE | if last { 0 } else { DESC_F_NEXT },
            (i + 1) as u16,
        );
    }
    let q = Queue::new(layout, &space, RequesterId(1));
    let chain = q.chain(0).unwrap();
    assert_eq!(Queue::writable_len(&chain), 8 * 0x0400_0000);
    let written = VirtioRng::new(5).handle(0, &q, &chain);
    assert_eq!(u64::from(written), MAX_REQUEST);
}

#[test]
fn a_chain_longer_than_one_generation_chunk_is_filled_end_to_end() {
    let (space, layout) = guest();
    let len = CHUNK as u32 + 40;
    descriptor(&space, 0, BUF, len, DESC_F_WRITE, 0);
    let q = Queue::new(layout, &space, RequesterId(1));
    let chain = q.chain(0).unwrap();
    assert_eq!(VirtioRng::new(3).handle(0, &q, &chain), len);
    // The stream continues across the chunk boundary rather than
    // restarting, which a naive loop gets wrong.
    let expected = stream(3, len as usize);
    for i in [0usize, CHUNK - 1, CHUNK, len as usize - 1] {
        let got = space
            .read(BUF + i as u64, Width::U8, MemAttrs::DEBUG)
            .unwrap() as u8;
        assert_eq!(got, expected[i], "byte {i}");
    }
}

#[test]
fn a_chain_with_nothing_writable_produces_nothing() {
    let (space, layout) = guest();
    descriptor(&space, 0, BUF, 32, 0, 0);
    let q = Queue::new(layout, &space, RequesterId(1));
    let chain = q.chain(0).unwrap();
    assert_eq!(VirtioRng::new(1).handle(0, &q, &chain), 0);
}

#[test]
fn a_reset_puts_the_stream_back_to_the_seed() {
    let rng = VirtioRng::new(9);
    let mut first = [0u8; 16];
    rng.fill(&mut first);
    rng.reset();
    let mut again = [0u8; 16];
    rng.fill(&mut again);
    assert_eq!(first, again);
}

#[test]
fn a_snapshot_carries_the_position_and_not_just_the_seed() {
    use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

    let saved = VirtioRng::new(5);
    let mut skip = [0u8; 24];
    saved.fill(&mut skip);

    let mut shape = MachineShape::new();
    shape.add_device("rng", "virtio.rng").unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("rng", "virtio.rng", 1).unwrap();
        saved.save(&mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let restored = VirtioRng::new(5);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("rng", "virtio.rng", 1, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();

    let mut a = [0u8; 16];
    let mut b = [0u8; 16];
    saved.fill(&mut a);
    restored.fill(&mut b);
    assert_eq!(a, b, "the stream continues where the snapshot left it");
}

#[test]
fn multi_descriptor_chains_are_filled_across_the_boundary() {
    let (space, layout) = guest();
    descriptor(&space, 0, BUF, 8, DESC_F_WRITE | DESC_F_NEXT, 1);
    descriptor(&space, 1, BUF + 0x100, 8, DESC_F_WRITE, 0);
    let q = Queue::new(layout, &space, RequesterId(1));
    let chain = q.chain(0).unwrap();
    assert_eq!(VirtioRng::new(11).handle(0, &q, &chain), 16);
    let expected = stream(11, 16);
    let first = space.read(BUF, Width::U64, MemAttrs::DEBUG).unwrap();
    let second = space
        .read(BUF + 0x100, Width::U64, MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(first.to_le_bytes()[..], expected[..8]);
    assert_eq!(second.to_le_bytes()[..], expected[8..]);
}
