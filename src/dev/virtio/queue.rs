//! Split virtqueues: descriptor tables, available rings and used rings.
//!
//! # Source
//!
//! *Virtual I/O Device (VIRTIO) Version 1.2*, OASIS Standard, §2.7 ("Split
//! Virtqueues") and its subsections. That document is free, complete and
//! normative, and it is the only thing that was read: `ROADMAP.md` §1 singles
//! out Linux's virtio *drivers* as the most common way the provenance rule gets
//! broken, so no driver source of any licence was opened.
//!
//! # The three rings
//!
//! ```text
//!   descriptor table   16 bytes each: { le64 addr, le32 len, le16 flags, le16 next }
//!   available ring     driver writes:  le16 flags, le16 idx, le16 ring[size]
//!   used ring          device writes:  le16 flags, le16 idx, { le32 id, le32 len }[size]
//! ```
//!
//! All three live in *guest* memory, which is why every access here goes
//! through an [`AddressSpace`] rather than through a slice: the device is a bus
//! master (`ROADMAP.md` §4.4) and its view is not necessarily the CPU's.
//!
//! # Nothing here trusts the guest
//!
//! A descriptor may point anywhere, claim any length, and chain to itself. So
//! every chain walk is bounded by the queue size (§2.7.7 makes a longer chain
//! illegal), every index is masked, and a descriptor that does not resolve ends
//! the chain instead of the process. A malicious or merely broken driver gets a
//! stalled queue, never a panic and never an unbounded allocation.

use alloc::vec::Vec;

use crate::core::space::{AddressSpace, MemAttrs, MemResult, RequesterId};
use crate::core::value::Width;

/// `VIRTQ_DESC_F_NEXT` — the buffer continues in `next` (§2.7.5).
pub const DESC_F_NEXT: u16 = 1;
/// `VIRTQ_DESC_F_WRITE` — the device writes this buffer, the driver reads it.
pub const DESC_F_WRITE: u16 = 2;
/// `VIRTQ_DESC_F_INDIRECT` — the buffer is itself a descriptor table (§2.7.7).
pub const DESC_F_INDIRECT: u16 = 4;

/// Bytes per descriptor (§2.7.5).
const DESC_SIZE: u64 = 16;

/// The largest queue this transport advertises.
///
/// The specification allows up to 32768; a smaller number keeps the bounded
/// walks below genuinely bounded and is plenty for a block device and an
/// entropy source.
pub const QUEUE_SIZE_MAX: u32 = 256;

/// Where a queue's three rings live and how big it is.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Layout {
    /// How many descriptors, which is also the ring length. Always a power of
    /// two (§2.7).
    pub size: u32,
    /// Guest-physical address of the descriptor table.
    pub desc: u64,
    /// Guest-physical address of the available ring (the "driver area").
    pub avail: u64,
    /// Guest-physical address of the used ring (the "device area").
    pub used: u64,
    /// Whether the driver has finished configuring it.
    pub ready: bool,
}

impl Layout {
    /// Whether the queue is usable: ready, sized, and with all three rings
    /// placed.
    #[must_use]
    pub fn is_live(&self) -> bool {
        self.ready && self.size > 0 && self.desc != 0 && self.avail != 0 && self.used != 0
    }
}

/// One descriptor, as read out of guest memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Descriptor {
    /// Guest-physical address of the buffer.
    pub addr: u64,
    /// How many bytes.
    pub len: u32,
    /// [`DESC_F_NEXT`] and friends.
    pub flags: u16,
    /// The next descriptor in the chain, when [`DESC_F_NEXT`] is set.
    pub next: u16,
}

impl Descriptor {
    /// Whether the device writes this buffer rather than reading it.
    #[must_use]
    pub fn is_write(&self) -> bool {
        self.flags & DESC_F_WRITE != 0
    }
}

/// A queue the device can walk, bound to the address space its DMA traverses.
#[derive(Debug)]
pub struct Queue<'a> {
    layout: Layout,
    space: &'a AddressSpace,
    attrs: MemAttrs,
}

impl<'a> Queue<'a> {
    /// Bind `layout` to the space the device masters.
    #[must_use]
    pub fn new(layout: Layout, space: &'a AddressSpace, requester: RequesterId) -> Queue<'a> {
        Queue {
            layout,
            space,
            attrs: MemAttrs::DEFAULT.with_requester(requester),
        }
    }

    /// The queue's layout.
    #[must_use]
    pub fn layout(&self) -> Layout {
        self.layout
    }

    /// The driver's `idx`: how many entries it has ever made available
    /// (§2.7.6). Wraps at 16 bits, so it is compared by difference, never by
    /// order.
    ///
    /// # Errors
    ///
    /// Whatever the address space refuses.
    pub fn avail_idx(&self) -> MemResult<u16> {
        self.read16(self.layout.avail.wrapping_add(2))
    }

    /// The head descriptor of the `n`th available entry.
    ///
    /// # Errors
    ///
    /// Whatever the address space refuses.
    pub fn avail_head(&self, n: u16) -> MemResult<u16> {
        let slot = u64::from(n % self.ring_len());
        self.read16(self.layout.avail.wrapping_add(4 + slot * 2))
    }

    /// Read one descriptor by index. Out-of-range indices return `None` rather
    /// than reading somewhere arbitrary.
    ///
    /// # Errors
    ///
    /// Whatever the address space refuses.
    pub fn descriptor(&self, index: u16) -> MemResult<Option<Descriptor>> {
        if u32::from(index) >= self.layout.size {
            return Ok(None);
        }
        let at = self.layout.desc.wrapping_add(u64::from(index) * DESC_SIZE);
        self.read_descriptor(at).map(Some)
    }

    /// Read the sixteen bytes of one descriptor at `at`.
    ///
    /// Every address here is the guest's: a ring base comes from two 32-bit
    /// register writes and an indirect table's from a descriptor, so either
    /// may sit at the very top of the address space. The arithmetic wraps, as
    /// the guest's own would, and the wrapped address is then simply one the
    /// space resolves or refuses — never an overflow in the host.
    fn read_descriptor(&self, at: u64) -> MemResult<Descriptor> {
        Ok(Descriptor {
            addr: self.read64(at)?,
            len: self.read32(at.wrapping_add(8))?,
            flags: self.read16(at.wrapping_add(12))?,
            next: self.read16(at.wrapping_add(14))?,
        })
    }

    /// Walk a descriptor chain from `head`, following [`DESC_F_INDIRECT`] one
    /// level deep as the specification allows (§2.7.7).
    ///
    /// The walk is bounded by the queue size **in total**, across the main
    /// table and every indirect table it names, so a chain that loops back on
    /// itself ends rather than spinning. §2.7.5.3.1: *"A driver MUST NOT
    /// create a descriptor chain longer than the Queue Size of the device."*
    /// An indirect table's own length is no bound at all — it is a `u32` the
    /// guest wrote, so a table whose first entry chains to itself would
    /// otherwise be walked a quarter of a billion times into a `Vec`.
    ///
    /// # Errors
    ///
    /// Whatever the address space refuses.
    pub fn chain(&self, head: u16) -> MemResult<Vec<Descriptor>> {
        let limit = self.layout.size as usize;
        let mut out = Vec::new();
        let mut index = head;
        for _ in 0..self.layout.size {
            if out.len() >= limit {
                break;
            }
            let Some(desc) = self.descriptor(index)? else {
                break;
            };
            if desc.flags & DESC_F_INDIRECT != 0 {
                self.walk_indirect(&desc, limit, &mut out)?;
            } else {
                out.push(desc);
            }
            if desc.flags & DESC_F_NEXT == 0 {
                break;
            }
            index = desc.next;
        }
        Ok(out)
    }

    /// Walk an indirect descriptor table. Nested indirection is illegal
    /// (§2.7.7), so a nested flag ends the walk rather than recursing.
    ///
    /// Stops once `out` holds `limit` descriptors — the queue size, which is
    /// the longest chain a driver may build whichever table it is in.
    fn walk_indirect(
        &self,
        desc: &Descriptor,
        limit: usize,
        out: &mut Vec<Descriptor>,
    ) -> MemResult<()> {
        let count = u64::from(desc.len) / DESC_SIZE;
        let mut index = 0u64;
        for _ in 0..count {
            if out.len() >= limit {
                return Ok(());
            }
            let entry = self.read_descriptor(desc.addr.wrapping_add(index * DESC_SIZE))?;
            if entry.flags & DESC_F_INDIRECT != 0 {
                return Ok(());
            }
            out.push(entry);
            if entry.flags & DESC_F_NEXT == 0 {
                return Ok(());
            }
            index = u64::from(entry.next);
            if index >= count {
                return Ok(());
            }
        }
        Ok(())
    }

    /// Publish a completed chain: append `(head, written)` to the used ring and
    /// bump its index (§2.7.8).
    ///
    /// The index is written **after** the entry, because the driver reads the
    /// index to decide whether the entry is there. Getting that order wrong
    /// gives a driver that occasionally reads a used entry that has not been
    /// written yet, which is the sort of bug that only appears under load.
    ///
    /// # Errors
    ///
    /// Whatever the address space refuses.
    pub fn publish(&self, used_idx: u16, head: u16, written: u32) -> MemResult<u16> {
        let slot = u64::from(used_idx % self.ring_len());
        let at = self.layout.used.wrapping_add(4 + slot * 8);
        self.write32(at, u32::from(head))?;
        self.write32(at.wrapping_add(4), written)?;
        let next = used_idx.wrapping_add(1);
        self.write16(self.layout.used.wrapping_add(2), next)?;
        Ok(next)
    }

    /// Read `dst.len()` bytes from a chain's readable buffers, in order.
    ///
    /// Returns how many bytes were filled, which is short when the chain holds
    /// less than was asked for.
    ///
    /// # Errors
    ///
    /// Whatever the address space refuses.
    pub fn read_chain(&self, chain: &[Descriptor], skip: u64, dst: &mut [u8]) -> MemResult<usize> {
        let mut skip = skip;
        let mut filled = 0usize;
        for desc in chain.iter().filter(|d| !d.is_write()) {
            let len = u64::from(desc.len);
            if skip >= len {
                skip -= len;
                continue;
            }
            let take = ((len - skip) as usize).min(dst.len() - filled);
            if take == 0 {
                break;
            }
            self.space.read_bytes(
                desc.addr.wrapping_add(skip),
                &mut dst[filled..filled + take],
                self.attrs,
            )?;
            filled += take;
            skip = 0;
            if filled == dst.len() {
                break;
            }
        }
        Ok(filled)
    }

    /// Write `src` into a chain's writable buffers, in order, starting `skip`
    /// bytes in.
    ///
    /// Returns how many bytes were placed.
    ///
    /// # Errors
    ///
    /// Whatever the address space refuses.
    pub fn write_chain(&self, chain: &[Descriptor], skip: u64, src: &[u8]) -> MemResult<usize> {
        let mut skip = skip;
        let mut done = 0usize;
        for desc in chain.iter().filter(|d| d.is_write()) {
            let len = u64::from(desc.len);
            if skip >= len {
                skip -= len;
                continue;
            }
            let take = ((len - skip) as usize).min(src.len() - done);
            if take == 0 {
                break;
            }
            self.space.write_bytes(
                desc.addr.wrapping_add(skip),
                &src[done..done + take],
                self.attrs,
            )?;
            done += take;
            skip = 0;
            if done == src.len() {
                break;
            }
        }
        Ok(done)
    }

    /// How many bytes of a chain the device may write.
    #[must_use]
    pub fn writable_len(chain: &[Descriptor]) -> u64 {
        chain
            .iter()
            .filter(|d| d.is_write())
            .map(|d| u64::from(d.len))
            .sum()
    }

    /// How many bytes of a chain the device may read.
    #[must_use]
    pub fn readable_len(chain: &[Descriptor]) -> u64 {
        chain
            .iter()
            .filter(|d| !d.is_write())
            .map(|d| u64::from(d.len))
            .sum()
    }

    /// The ring length, never zero so the modulo below is always defined.
    fn ring_len(&self) -> u16 {
        self.layout.size.clamp(1, u32::from(u16::MAX)) as u16
    }

    fn read16(&self, at: u64) -> MemResult<u16> {
        self.space
            .read(at, Width::U16, self.attrs)
            .map(|v| v as u16)
    }

    fn read32(&self, at: u64) -> MemResult<u32> {
        self.space
            .read(at, Width::U32, self.attrs)
            .map(|v| v as u32)
    }

    fn read64(&self, at: u64) -> MemResult<u64> {
        self.space.read(at, Width::U64, self.attrs)
    }

    fn write16(&self, at: u64, value: u16) -> MemResult {
        self.space
            .write(at, Width::U16, u64::from(value), self.attrs)
    }

    fn write32(&self, at: u64, value: u32) -> MemResult {
        self.space
            .write(at, Width::U32, u64::from(value), self.attrs)
    }
}

#[cfg(test)]
mod tests;
