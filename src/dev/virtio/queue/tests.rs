use super::*;
use crate::core::space::{RamStore, Region};
use alloc::sync::Arc;

/// A guest with 64 KiB at zero, and a queue laid out in it.
struct Guest {
    space: AddressSpace,
    layout: Layout,
}

/// Where the three rings go in the test guest.
const DESC: u64 = 0x1000;
const AVAIL: u64 = 0x2000;
const USED: u64 = 0x3000;
const SIZE: u32 = 8;

impl Guest {
    fn new() -> Guest {
        let space = AddressSpace::new("mem", 64);
        space
            .topology()
            .map(Region::ram("ram", Arc::new(RamStore::new(0x1_0000))), 0)
            .unwrap();
        Guest {
            space,
            layout: Layout {
                size: SIZE,
                desc: DESC,
                avail: AVAIL,
                used: USED,
                ready: true,
            },
        }
    }

    fn queue(&self) -> Queue<'_> {
        Queue::new(self.layout, &self.space, RequesterId(1))
    }

    fn poke(&self, at: u64, width: Width, value: u64) {
        self.space
            .write(at, width, value, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn desc(&self, index: u64, addr: u64, len: u32, flags: u16, next: u16) {
        let at = DESC + index * DESC_SIZE;
        self.poke(at, Width::U64, addr);
        self.poke(at + 8, Width::U32, u64::from(len));
        self.poke(at + 12, Width::U16, u64::from(flags));
        self.poke(at + 14, Width::U16, u64::from(next));
    }

    fn offer(&self, idx: u16, head: u16) {
        self.poke(
            AVAIL + 4 + u64::from(idx % SIZE as u16) * 2,
            Width::U16,
            u64::from(head),
        );
        self.poke(AVAIL + 2, Width::U16, u64::from(idx + 1));
    }

    fn read(&self, at: u64, width: Width) -> u64 {
        self.space.read(at, width, MemAttrs::DEBUG).unwrap()
    }
}

#[test]
fn a_chain_is_walked_in_order_and_ends_without_the_next_flag() {
    let g = Guest::new();
    g.desc(0, 0x8000, 4, DESC_F_NEXT, 1);
    g.desc(1, 0x9000, 8, DESC_F_NEXT | DESC_F_WRITE, 2);
    g.desc(2, 0xa000, 1, DESC_F_WRITE, 0);
    let q = g.queue();
    let chain = q.chain(0).unwrap();
    assert_eq!(chain.len(), 3);
    assert_eq!(chain[0].addr, 0x8000);
    assert!(!chain[0].is_write());
    assert!(chain[2].is_write());
    assert_eq!(Queue::readable_len(&chain), 4);
    assert_eq!(Queue::writable_len(&chain), 9);
}

#[test]
fn a_chain_that_loops_back_on_itself_ends_rather_than_spinning() {
    // Nothing here trusts the guest. A driver that writes `next = 0` on
    // descriptor 0 must not hang the emulator.
    let g = Guest::new();
    g.desc(0, 0x8000, 4, DESC_F_NEXT, 0);
    let chain = g.queue().chain(0).unwrap();
    assert_eq!(chain.len(), SIZE as usize, "bounded by the queue size");
}

#[test]
fn a_descriptor_index_past_the_table_ends_the_chain() {
    let g = Guest::new();
    g.desc(0, 0x8000, 4, DESC_F_NEXT, 99);
    let chain = g.queue().chain(0).unwrap();
    assert_eq!(chain.len(), 1);
    assert_eq!(g.queue().descriptor(99).unwrap(), None);
}

#[test]
fn an_indirect_table_is_followed_one_level_and_no_further() {
    let g = Guest::new();
    // A descriptor pointing at a table of two entries at 0x4000.
    g.desc(0, 0x4000, 2 * DESC_SIZE as u32, DESC_F_INDIRECT, 0);
    for (i, (addr, flags, next)) in [(0x8000u64, DESC_F_NEXT, 1u16), (0x9000, DESC_F_WRITE, 0)]
        .into_iter()
        .enumerate()
    {
        let at = 0x4000 + i as u64 * DESC_SIZE;
        g.poke(at, Width::U64, addr);
        g.poke(at + 8, Width::U32, 16);
        g.poke(at + 12, Width::U16, u64::from(flags));
        g.poke(at + 14, Width::U16, u64::from(next));
    }
    let chain = g.queue().chain(0).unwrap();
    assert_eq!(chain.len(), 2);
    assert_eq!(chain[1].addr, 0x9000);

    // A nested indirect is illegal and ends the walk.
    g.poke(0x4000 + 12, Width::U16, u64::from(DESC_F_INDIRECT));
    assert!(g.queue().chain(0).unwrap().is_empty());
}

#[test]
fn an_indirect_table_that_loops_is_bounded_by_the_queue_size() {
    // The table claims 65536 entries and its first one chains to itself.
    // §2.7.5.3.1 caps a chain at the queue size, so that is where the walk
    // stops — not at the table length, which is a number the guest wrote
    // and may be 2^28.
    let g = Guest::new();
    g.desc(0, 0x4000, 0x1_0000 * DESC_SIZE as u32, DESC_F_INDIRECT, 0);
    g.poke(0x4000, Width::U64, 0x8000);
    g.poke(0x4000 + 8, Width::U32, 16);
    g.poke(0x4000 + 12, Width::U16, u64::from(DESC_F_NEXT));
    g.poke(0x4000 + 14, Width::U16, 0);
    let chain = g.queue().chain(0).unwrap();
    assert_eq!(chain.len(), SIZE as usize, "bounded by the queue size");

    // And a main-table chain of indirect descriptors is bounded in total,
    // not per table.
    g.desc(
        0,
        0x4000,
        0x1_0000 * DESC_SIZE as u32,
        DESC_F_INDIRECT | DESC_F_NEXT,
        0,
    );
    let chain = g.queue().chain(0).unwrap();
    assert_eq!(chain.len(), SIZE as usize, "in total, not per table");
}

#[test]
fn a_ring_at_the_top_of_the_address_space_is_refused_not_overflowed() {
    // The three ring bases are 64 bits the driver wrote. One placed so
    // that a field offset carries out of 64 bits must be an access the
    // space refuses, not an arithmetic overflow in the host.
    let g = Guest::new();
    let top = Layout {
        size: SIZE,
        desc: u64::MAX - 15,
        avail: u64::MAX - 1,
        used: u64::MAX - 3,
        ready: true,
    };
    let q = Queue::new(top, &g.space, RequesterId(1));
    // `avail + 2` and `avail + 4 + slot * 2` wrap to low RAM, which reads.
    assert!(q.avail_idx().is_ok());
    assert!(q.avail_head(3).is_ok());
    // Descriptor 1 starts at the wrapped address 0.
    assert!(q.descriptor(1).is_ok());
    let _ = q.publish(0, 0, 0);

    // And one placed so that a field itself straddles the top: whatever
    // the space answers, it is an answer.
    let straddle = Layout {
        avail: u64::MAX - 2,
        used: u64::MAX - 4,
        desc: u64::MAX - 17,
        ..top
    };
    let q = Queue::new(straddle, &g.space, RequesterId(1));
    let _ = q.avail_idx();
    let _ = q.descriptor(1);
    let _ = q.publish(0, 0, 0);

    // A buffer whose address plus the skip carries out likewise.
    let chain = [Descriptor {
        addr: u64::MAX,
        len: 8,
        flags: DESC_F_WRITE,
        next: 0,
    }];
    let _ = q.write_chain(&chain, 4, &[1, 2]);
    let chain = [Descriptor {
        addr: u64::MAX,
        len: 8,
        flags: 0,
        next: 0,
    }];
    let mut two = [0u8; 2];
    let _ = q.read_chain(&chain, 4, &mut two);
}

#[test]
fn reading_and_writing_a_chain_crosses_descriptor_boundaries() {
    let g = Guest::new();
    g.desc(0, 0x8000, 2, DESC_F_NEXT, 1);
    g.desc(1, 0x8100, 2, DESC_F_NEXT, 2);
    g.desc(2, 0x9000, 4, DESC_F_WRITE, 0);
    for (i, byte) in [1u64, 2].into_iter().enumerate() {
        g.poke(0x8000 + i as u64, Width::U8, byte);
    }
    for (i, byte) in [3u64, 4].into_iter().enumerate() {
        g.poke(0x8100 + i as u64, Width::U8, byte);
    }

    let q = g.queue();
    let chain = q.chain(0).unwrap();
    let mut buf = [0u8; 4];
    assert_eq!(q.read_chain(&chain, 0, &mut buf).unwrap(), 4);
    assert_eq!(buf, [1, 2, 3, 4]);

    // And `skip` lands inside the second descriptor.
    let mut two = [0u8; 2];
    assert_eq!(q.read_chain(&chain, 1, &mut two).unwrap(), 2);
    assert_eq!(two, [2, 3]);

    assert_eq!(q.write_chain(&chain, 0, &[9, 8, 7, 6]).unwrap(), 4);
    assert_eq!(g.read(0x9000, Width::U32), 0x0607_0809);
}

#[test]
fn a_short_chain_reads_and_writes_short_rather_than_running_off_the_end() {
    let g = Guest::new();
    g.desc(0, 0x8000, 2, 0, 0);
    let q = g.queue();
    let chain = q.chain(0).unwrap();
    let mut buf = [0xffu8; 8];
    assert_eq!(q.read_chain(&chain, 0, &mut buf).unwrap(), 2);
    assert_eq!(
        q.write_chain(&chain, 0, &[1, 2, 3]).unwrap(),
        0,
        "no writable buffer"
    );
}

#[test]
fn the_used_index_is_written_after_the_entry() {
    let g = Guest::new();
    let q = g.queue();
    assert_eq!(q.publish(0, 3, 512).unwrap(), 1);
    assert_eq!(g.read(USED + 4, Width::U32), 3, "the head");
    assert_eq!(g.read(USED + 8, Width::U32), 512, "how much was written");
    assert_eq!(g.read(USED + 2, Width::U16), 1, "and then the index");
}

#[test]
fn the_available_ring_wraps_at_the_queue_size_not_at_the_index() {
    let g = Guest::new();
    // Index 9 in a queue of 8 is slot 1.
    g.offer(9, 5);
    let q = g.queue();
    assert_eq!(q.avail_idx().unwrap(), 10);
    assert_eq!(q.avail_head(9).unwrap(), 5);
    assert_eq!(q.avail_head(1).unwrap(), 5, "the same slot");
}

#[test]
fn a_queue_is_live_only_once_every_ring_is_placed() {
    let mut layout = Layout::default();
    assert!(!layout.is_live());
    layout.size = 8;
    layout.desc = 0x1000;
    layout.avail = 0x2000;
    layout.used = 0x3000;
    assert!(!layout.is_live(), "not until the driver says ready");
    layout.ready = true;
    assert!(layout.is_live());
}
