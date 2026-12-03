//! The RP2350 XIP cache's tag and data memories (datasheet §4.4.1), as
//! [`rp.qmi`](super::qmi) consults them.
//!
//! 16 kB, two ways of 1024 sets of 8-byte lines, over the 26-bit XIP
//! address space: a line's set is address bits 12:3, its tag bits 25:13.
//! Each line is invalid, clean, dirty or **pinned** (§4.4.1.2), and this
//! structure keeps that state, the tags, the data memory and the random
//! eviction choice:
//!
//! * [`Cache::access`] is a cached access: a lookup, and on a miss an
//!   allocation into a randomly chosen way — which fails, demoting the
//!   access to an uncached one, when that way holds a pinned line
//!   (§4.4.1.3). It says whether it hit, which is what `CTR_HIT` counts.
//! * [`Cache::maintain`] is a write to the maintenance window
//!   (§4.4.1.1): invalidate or clean by set/way or by address, and pin.
//! * A pinned line is cache-as-SRAM: [`Cache::pinned_line`] finds the line
//!   an address is pinned in, and its 8 bytes of data memory are what a
//!   cached access there reads and writes.
//!
//! **What a clean or dirty line holds is not kept.** The model's flash is
//! coherent with the cache by construction — a window read is the array,
//! and flash changes only through direct mode, after which pico-sdk and the
//! boot ROM invalidate anyway — so a clean line would only ever hold what
//! the array holds. Only pinned lines need their bytes. A write through a
//! writable window to a PSRAM goes straight to the part, and the line it
//! allocates is marked dirty for the state machine's sake only.
//!
//! **Eviction** picks a way with a 16-bit Galois LFSR stepped once per
//! allocation: "cache eviction policy is random", deterministically here.
//!
//! Sources: the RP2350 datasheet §4.4.1 and Table 450; the boot ROM's
//! `varm_misc.S` (BSD-3-Clause) for how it flushes and pins. No emulator
//! source of any licence was consulted.

use alloc::vec;
use alloc::vec::Vec;

use crate::core::error::{Error, Result};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};

/// Lines per way.
pub const SETS: usize = 1024;
/// Bytes per line.
pub const LINE: u64 = 8;
/// Lines in the cache.
pub const LINES: usize = 2 * SETS;

const INVALID: u8 = 0;
const CLEAN: u8 = 1;
const DIRTY: u8 = 2;
const PINNED: u8 = 3;

/// The maintenance operations, by the address's three low bits.
const OP_INVALIDATE_SET_WAY: u64 = 0;
const OP_CLEAN_SET_WAY: u64 = 1;
const OP_INVALIDATE_ADDRESS: u64 = 2;
const OP_CLEAN_ADDRESS: u64 = 3;
const OP_PIN: u64 = 7;

/// Which ways an access may use: both, or the one `SPLIT_WAYS` gives its
/// security state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ways {
    /// Either way.
    Both,
    /// Way 0 (`SPLIT_WAYS`, a Secure access) or way 1 (Non-secure).
    Only(usize),
}

/// What [`Cache::access`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// The line was allocated: a hit. `Some(line)` when it is pinned, whose
    /// data memory the access is served from.
    Hit(Option<usize>),
    /// A miss that allocated a line.
    Allocated,
    /// A miss whose eviction chose a pinned line: an uncached access.
    Demoted,
}

/// The tag memory, the data memory of pinned lines, and the eviction
/// generator.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cache {
    /// Per line (`way * SETS + set`): the state in the low two bits, the
    /// tag (address bits 25:13) above.
    tags: Vec<u16>,
    /// The data memory, `LINES * LINE` bytes; empty until a line is pinned.
    data: Vec<u8>,
    lfsr: u16,
    /// How many lines are pinned, so that an unpinned cache costs one load
    /// to rule out.
    pinned: usize,
    /// How many of those are in each 4 MiB pane of chip select 0's window,
    /// where the flash may otherwise be presented as plain memory.
    panes: [u16; 4],
}

impl Default for Cache {
    fn default() -> Cache {
        Cache::new()
    }
}

fn set_of(addr: u64) -> usize {
    ((addr >> 3) as usize) & (SETS - 1)
}

/// Which 4 MiB pane of chip select 0 an XIP address is in.
fn pane_of(addr: u64) -> Option<usize> {
    (addr < 0x0100_0000).then_some((addr >> 22) as usize)
}

fn tag_of(addr: u64) -> u16 {
    ((addr >> 13) & 0x1fff) as u16
}

impl Cache {
    /// Every line invalid, as the boot ROM leaves it.
    #[must_use]
    pub fn new() -> Cache {
        Cache {
            tags: vec![0; LINES],
            data: Vec::new(),
            lfsr: 0xace1,
            pinned: 0,
            panes: [0; 4],
        }
    }

    fn state(&self, line: usize) -> u8 {
        (self.tags[line] & 3) as u8
    }

    fn set_line(&mut self, line: usize, state: u8, tag: u16) {
        if self.state(line) == PINNED {
            self.pinned -= 1;
            if let Some(pane) = pane_of(self.line_address(line)) {
                self.panes[pane] -= 1;
            }
        }
        self.tags[line] = (tag << 2) | u16::from(state);
        if state == PINNED {
            self.pinned += 1;
            if let Some(pane) = pane_of(self.line_address(line)) {
                self.panes[pane] += 1;
            }
        }
    }

    /// One bit per 4 MiB pane of chip select 0 that holds a pinned line.
    #[must_use]
    pub fn pinned_panes(&self) -> u8 {
        self.panes
            .iter()
            .enumerate()
            .fold(0, |mask, (pane, &n)| mask | u8::from(n != 0) << pane)
    }

    /// The line `addr` is allocated in, if any, among `ways`.
    fn lookup(&self, addr: u64, ways: Ways) -> Option<usize> {
        let set = set_of(addr);
        let tag = tag_of(addr);
        let candidates = match ways {
            Ways::Both => [Some(set), Some(SETS + set)],
            Ways::Only(w) => [Some(w * SETS + set), None],
        };
        candidates
            .into_iter()
            .flatten()
            .find(|&line| self.state(line) != INVALID && self.tags[line] >> 2 == tag)
    }

    /// Whether any line is pinned.
    #[must_use]
    pub fn any_pinned(&self) -> bool {
        self.pinned != 0
    }

    /// The pinned line `addr` hits, among `ways`.
    #[must_use]
    pub fn pinned_line(&self, addr: u64, ways: Ways) -> Option<usize> {
        if self.pinned == 0 {
            return None;
        }
        self.lookup(addr, ways)
            .filter(|&line| self.state(line) == PINNED)
    }

    /// The address a line holds: its tag and its set.
    fn line_address(&self, line: usize) -> u64 {
        (u64::from(self.tags[line] >> 2) << 13) | ((line % SETS) as u64) << 3
    }

    /// A cached access to `addr`: look it up, and on a miss allocate a line
    /// for it in a way chosen at random (a write allocates dirty).
    pub fn access(&mut self, addr: u64, ways: Ways, write: bool) -> Outcome {
        if let Some(line) = self.lookup(addr, ways) {
            match self.state(line) {
                PINNED => return Outcome::Hit(Some(line)),
                CLEAN if write => self.set_line(line, DIRTY, tag_of(addr)),
                _ => {}
            }
            return Outcome::Hit(None);
        }
        let way = match ways {
            Ways::Only(w) => w,
            Ways::Both => usize::from(self.step()),
        };
        let line = way * SETS + set_of(addr);
        if self.state(line) == PINNED {
            return Outcome::Demoted;
        }
        self.set_line(line, if write { DIRTY } else { CLEAN }, tag_of(addr));
        Outcome::Allocated
    }

    /// One step of the eviction generator: its low bit.
    fn step(&mut self) -> u8 {
        let bit = self.lfsr & 1;
        self.lfsr >>= 1;
        if bit != 0 {
            self.lfsr ^= 0xb400;
        }
        (self.lfsr & 1) as u8
    }

    /// A write to the maintenance window at `offset` (a 26-bit XIP address
    /// whose three low bits are the operation).
    pub fn maintain(&mut self, offset: u64) {
        let addr = offset & !7;
        // By set/way: bit 13 is the way, bits 12:3 the set.
        let set_way = (((addr >> 13) & 1) as usize) * SETS + set_of(addr);
        match offset & 7 {
            OP_INVALIDATE_SET_WAY => self.set_line(set_way, INVALID, 0),
            OP_CLEAN_SET_WAY => {
                if self.state(set_way) == DIRTY {
                    let tag = self.tags[set_way] >> 2;
                    self.set_line(set_way, CLEAN, tag);
                }
            }
            OP_INVALIDATE_ADDRESS => {
                if let Some(line) = self.lookup(addr, Ways::Both) {
                    self.set_line(line, INVALID, 0);
                }
            }
            OP_CLEAN_ADDRESS => {
                if let Some(line) = self.lookup(addr, Ways::Both)
                    && self.state(line) == DIRTY
                {
                    self.set_line(line, CLEAN, tag_of(addr));
                }
            }
            OP_PIN => {
                // "An implicit invalidate-by-address ... so that each
                // address is allocated in only one cache way", then the
                // set/way the address names is pinned at it. Nothing is
                // copied.
                if let Some(line) = self.lookup(addr, Ways::Both) {
                    self.set_line(line, INVALID, 0);
                }
                self.set_line(set_way, PINNED, tag_of(addr));
                if self.data.is_empty() {
                    self.data = vec![0; LINES * LINE as usize];
                }
            }
            // 4, 5, 6: no operation is listed.
            _ => {}
        }
    }

    /// Read `dst.len()` bytes of pinned `line`'s data memory, from `addr`
    /// within it onwards.
    pub fn read_line(&self, line: usize, addr: u64, dst: &mut [u8]) {
        let at = line * LINE as usize + (addr % LINE) as usize;
        for (k, byte) in dst.iter_mut().enumerate() {
            *byte = self.data.get(at + k).copied().unwrap_or(0);
        }
    }

    /// Write into pinned `line`'s data memory.
    pub fn write_line(&mut self, line: usize, addr: u64, src: &[u8]) {
        let at = line * LINE as usize + (addr % LINE) as usize;
        if let Some(dst) = self.data.get_mut(at..at + src.len()) {
            dst.copy_from_slice(src);
        }
    }

    /// Append the tags, the generator and the data memory.
    ///
    /// # Errors
    ///
    /// As the writer.
    pub fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        for tag in &self.tags {
            w.write_u16(*tag)?;
        }
        w.write_u16(self.lfsr)?;
        w.write_bytes(&self.data)
    }

    /// Read what [`Cache::save`] wrote.
    ///
    /// # Errors
    ///
    /// As the reader, or a data memory of the wrong size.
    pub fn load(r: &mut ChunkReader<'_>) -> Result<Cache> {
        let mut cache = Cache::new();
        for line in 0..LINES {
            let word = r.read_u16()?;
            cache.set_line(line, (word & 3) as u8, word >> 2);
        }
        cache.lfsr = r.read_u16()?;
        if cache.lfsr == 0 {
            return Err(Error::State("an XIP cache snapshot's LFSR is zero".into()));
        }
        let data = r.read_bytes()?;
        if !data.is_empty() && data.len() != LINES * LINE as usize {
            return Err(Error::State(
                "an XIP cache snapshot's data memory is not 16 kB".into(),
            ));
        }
        cache.data = data.to_vec();
        if cache.pinned != 0 && cache.data.is_empty() {
            cache.data = vec![0; LINES * LINE as usize];
        }
        Ok(cache)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `pin_xip_ram` in the boot ROM: op 7 at `0x03ffc007 + 8k`, k from
    /// 2047 down to 0, which pins every line at `0x13ffc000`.
    fn pin_xip_ram(cache: &mut Cache) {
        for k in (0..LINES as u64).rev() {
            cache.maintain(0x03ff_c000 + 8 * k + OP_PIN);
        }
    }

    #[test]
    fn the_boot_roms_pin_makes_the_last_sixteen_kilobytes_ram() {
        let mut cache = Cache::new();
        pin_xip_ram(&mut cache);
        assert_eq!(cache.pinned, LINES);
        for addr in [0x03ff_c000u64, 0x03ff_dff8, 0x03ff_e000, 0x03ff_fff8] {
            let line = cache.pinned_line(addr, Ways::Both).expect("pinned");
            cache.write_line(line, addr + 3, &[0xa5]);
            let mut byte = [0];
            cache.read_line(line, addr + 3, &mut byte);
            assert_eq!(byte[0], 0xa5);
        }
        // Every line is distinct.
        let mut seen: Vec<usize> = (0..LINES as u64)
            .map(|k| cache.pinned_line(0x03ff_c000 + 8 * k, Ways::Both).unwrap())
            .collect();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), LINES);
        assert_eq!(cache.pinned_panes(), 0, "all of it above the chip selects");
        // A full cache pinned: every other access is demoted.
        assert_eq!(cache.access(0x100, Ways::Both, false), Outcome::Demoted);
        // flash_flush_cache: op 0 over the same addresses unpins all.
        for k in 0..LINES as u64 {
            cache.maintain(0x03ff_c000 + 8 * k);
        }
        assert!(!cache.any_pinned());
        assert_eq!(cache.pinned_line(0x03ff_c000, Ways::Both), None);
    }

    #[test]
    fn a_second_access_to_a_line_hits_until_it_is_invalidated() {
        let mut cache = Cache::new();
        assert_eq!(cache.access(0x1234, Ways::Both, false), Outcome::Allocated);
        assert_eq!(cache.access(0x1230, Ways::Both, false), Outcome::Hit(None));
        assert_eq!(
            cache.access(0x1238, Ways::Both, false),
            Outcome::Allocated,
            "the next line"
        );
        cache.maintain(0x1230 + OP_INVALIDATE_ADDRESS);
        assert_eq!(cache.access(0x1234, Ways::Both, false), Outcome::Allocated);
        // Three addresses in one set: two ways, so one of the first two
        // has gone.
        let set_stride = (SETS as u64) * LINE;
        let a = 0x40;
        for k in 0..3 {
            cache.access(a + k * set_stride, Ways::Both, false);
        }
        let hits = (0..3)
            .filter(|k| cache.lookup(a + k * set_stride, Ways::Both).is_some())
            .count();
        assert_eq!(hits, 2);
    }

    #[test]
    fn split_ways_keeps_secure_and_non_secure_apart() {
        let mut cache = Cache::new();
        assert_eq!(
            cache.access(0x800, Ways::Only(0), false),
            Outcome::Allocated
        );
        assert_eq!(
            cache.access(0x800, Ways::Only(1), false),
            Outcome::Allocated
        );
        assert_eq!(
            cache.access(0x800, Ways::Only(0), false),
            Outcome::Hit(None)
        );
    }

    #[test]
    fn pinning_one_way_halves_the_cache_and_pinning_twice_overwrites() {
        let mut cache = Cache::new();
        // Way 1, set 5, at two addresses equal modulo the cache size.
        let at = |base: u64| base | 1 << 13 | 5 << 3 | OP_PIN;
        cache.maintain(at(0x0200_0000));
        assert_eq!(cache.pinned_panes(), 0);
        cache.maintain(at(0x0040_0000));
        assert_eq!(cache.pinned_panes(), 0b10, "over the flash's second pane");
        assert!(cache.pinned_line(0x0040_2028, Ways::Both).is_some());
        cache.maintain(at(0x0200_0000));
        assert_eq!(cache.pinned_panes(), 0);
        assert!(cache.pinned_line(0x0200_2028, Ways::Both).is_some());
        cache.maintain(at(0x0300_0000));
        assert_eq!(cache.pinned, 1, "the second pin overwrote the first");
        assert!(cache.pinned_line(0x0200_2028, Ways::Both).is_none());
        assert!(cache.pinned_line(0x0300_2028, Ways::Both).is_some());
        // Clean leaves a pinned line pinned; invalidate releases it.
        cache.maintain(0x0300_2028 + OP_CLEAN_ADDRESS);
        assert!(cache.any_pinned());
        cache.maintain(0x0300_2028 + OP_INVALIDATE_ADDRESS);
        assert!(!cache.any_pinned());
    }
}
