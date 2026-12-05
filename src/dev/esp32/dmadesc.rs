//! The linked-list descriptor every Espressif DMA engine walks, and the
//! walker the S3's GDMA ([`super::gdma`]) and the ESP32's I2S in-link
//! ([`super::i2s`]) share.
//!
//! # The descriptor
//!
//! Three words in internal RAM (ESP32 TRM v5.9 §2.3.2, "Linked List";
//! ESP32-S3 TRM v1.8 §3.4.1):
//!
//! ```text
//!   DW0  [31] owner   [30] suc_eof   [28] err_eof   [23:12] length   [11:0] size
//!   DW1  buffer address
//!   DW2  next descriptor address (0: the last)
//! ```
//!
//! `owner` is 1 while the DMA may use the buffer. A receive descriptor is
//! written back when the engine is done with it: `owner` cleared, `length`
//! the bytes stored, `suc_eof` set if those bytes end a transfer phase
//! (§3.4.1: "hardware will set it to 1 after receiving data containing the
//! EOF flag"). A transmit descriptor's `length` is what to send, its
//! `suc_eof` says the data ends a phase, and it is written back (`owner`
//! cleared) only if the channel's auto-write-back bit is set.
//!
//! "If the length of data received is smaller than the size of the buffer,
//! the GDMA controller will not use available space of the buffer in the
//! next transaction" (§3.4.1; ESP32 §2.3.2 says the same): an EOF closes the
//! descriptor it lands in.
//!
//! # The walker and the bus
//!
//! The walker's state is in its own lock, and no lock is held across a bus
//! access: a step reserves what it will do under the lock, performs the bus
//! accesses with it released, and comes back. A start, stop or reset in
//! between bumps `epoch`, and a step that finds the epoch moved abandons
//! what it was doing. The engine is instantaneous — there is no bandwidth,
//! arbitration or FIFO latency, so data handed to [`receive`] is in memory
//! when it returns.
//!
//! # Choices the manuals leave open
//!
//! * A receive descriptor of size 0 is a descriptor error: it can hold
//!   nothing, and accepting it would spin on a list of them.
//! * A transmit walk gives up after [`EMPTY_HOPS`] descriptors in a row that
//!   moved no byte, as if stalled, so a ring of empty descriptors cannot hang
//!   the emulator.
//! * A bus fault reading a descriptor is a descriptor error; a bus fault on a
//!   data access drops that data and is otherwise ignored.

use alloc::vec::Vec;

use crate::core::error::{Error, Result};
use crate::core::space::{AddressSpace, MemAttrs};
use crate::core::state::{Sink, Source};
use crate::core::sync::Mutex;
use crate::core::value::Width;

/// `DW0[31]`: the DMA owns the buffer.
pub(crate) const OWNER: u32 = 1 << 31;
/// `DW0[30]`: the data ends a transfer phase.
pub(crate) const SUC_EOF: u32 = 1 << 30;
const FIELD: u32 = 0xfff;

/// How many descriptors in a row a transmit walk may cross without moving a
/// byte before it stops.
pub(crate) const EMPTY_HOPS: u32 = 64;

/// What a walk raised, for the device to map onto its own interrupt bits.
pub(crate) mod cause {
    /// A descriptor was finished with (`IN_DONE`/`OUT_DONE`).
    pub(crate) const DONE: u32 = 1 << 0;
    /// A descriptor with EOF was finished (`IN_SUC_EOF`/`OUT_EOF`).
    pub(crate) const EOF: u32 = 1 << 1;
    /// A descriptor failed its checks (`IN_DSCR_ERR`/`OUT_DSCR_ERR`).
    pub(crate) const DSCR_ERR: u32 = 1 << 2;
    /// Receive data arrived with no descriptor left (`IN_DSCR_EMPTY`).
    pub(crate) const DSCR_EMPTY: u32 = 1 << 3;
    /// A transmit list's EOF descriptor was sent (`OUT_TOTAL_EOF`).
    pub(crate) const TOTAL_EOF: u32 = 1 << 4;
}

/// What a channel checks, read from its configuration at the time of a walk.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Rules {
    /// Refuse a descriptor whose `owner` is 0 (`*_CHECK_OWNER`).
    pub check_owner: bool,
    /// Whether a buffer address is one the engine may use.
    pub buffer_ok: fn(u32) -> bool,
    /// Clear `owner` in a finished transmit descriptor (`OUT_AUTO_WRBACK`).
    pub write_back: bool,
}

/// Any buffer address is acceptable.
pub(crate) fn any_buffer(_addr: u32) -> bool {
    true
}

/// One fetched descriptor.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct Dscr {
    pub addr: u32,
    pub dw0: u32,
    pub buf: u32,
    pub next: u32,
}

impl Dscr {
    fn size(&self) -> u32 {
        self.dw0 & FIELD
    }

    fn length(&self) -> u32 {
        (self.dw0 >> 12) & FIELD
    }
}

/// One direction of one channel: where its list stands.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct Walker {
    /// Started and not stopped, reset or halted by an error.
    pub running: bool,
    /// The next descriptor to fetch; 0 once the list has ended.
    pub next: u32,
    /// The descriptor in use.
    pub cur: Option<Dscr>,
    /// Bytes stored into (receive) or taken from (transmit) `cur`.
    pub done: u32,
    /// The descriptor before `cur`.
    pub prev: u32,
    /// The last descriptor fetched, whose `DW2` a restart re-reads.
    pub last: u32,
    /// A restart was asked for and not yet used.
    pub restart: bool,
    /// The last descriptor finished with EOF (`*_EOF_DES_ADDR`).
    pub eof_addr: u32,
    /// That descriptor's buffer (`OUT_EOF_BFR_DES_ADDR`).
    pub eof_bfr: u32,
    /// Bumped by every start, stop and reset.
    pub epoch: u32,
}

impl Walker {
    /// Load the list at `first` and run (`*LINK_START`).
    pub(crate) fn start(&mut self, first: u32) {
        self.running = true;
        self.next = first;
        self.cur = None;
        self.done = 0;
        self.restart = false;
        self.epoch = self.epoch.wrapping_add(1);
    }

    /// Stop (`*LINK_STOP`): the descriptor in use is kept for a restart.
    pub(crate) fn stop(&mut self) {
        self.running = false;
        self.epoch = self.epoch.wrapping_add(1);
    }

    /// Mount descriptors appended to the list (`*LINK_RESTART`, S3 §3.4.5):
    /// a list that has ended re-reads its last descriptor's `DW2`.
    pub(crate) fn restart(&mut self) {
        self.running = true;
        self.restart = true;
    }

    /// The channel's reset (`*_RST`): its state machine back to idle. The
    /// EOF-address registers keep what they hold.
    pub(crate) fn reset(&mut self) {
        *self = Walker {
            eof_addr: self.eof_addr,
            eof_bfr: self.eof_bfr,
            epoch: self.epoch.wrapping_add(1),
            ..Walker::default()
        };
    }

    /// The descriptor state machine is idle (`*LINK_PARK`).
    pub(crate) fn parked(&self) -> bool {
        !self.running || (self.cur.is_none() && self.next == 0 && !self.restart)
    }

    /// The address of the descriptor in use, or 0.
    pub(crate) fn current(&self) -> u32 {
        self.cur.map_or(0, |d| d.addr)
    }

    pub(crate) fn save<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        w.write_bool(self.running)?;
        w.write_u32(self.next)?;
        match self.cur {
            None => w.write_bool(false)?,
            Some(d) => {
                w.write_bool(true)?;
                for v in [d.addr, d.dw0, d.buf, d.next] {
                    w.write_u32(v)?;
                }
            }
        }
        for v in [self.done, self.prev, self.last] {
            w.write_u32(v)?;
        }
        w.write_bool(self.restart)?;
        w.write_u32(self.eof_addr)?;
        w.write_u32(self.eof_bfr)?;
        w.write_u32(self.epoch)
    }

    pub(crate) fn load<'a, S: Source<'a> + ?Sized>(r: &mut S) -> Result<Walker> {
        let running = r.read_bool()?;
        let next = r.read_u32()?;
        let cur = if r.read_bool()? {
            Some(Dscr {
                addr: r.read_u32()?,
                dw0: r.read_u32()?,
                buf: r.read_u32()?,
                next: r.read_u32()?,
            })
        } else {
            None
        };
        let w = Walker {
            running,
            next,
            cur,
            done: r.read_u32()?,
            prev: r.read_u32()?,
            last: r.read_u32()?,
            restart: r.read_bool()?,
            eof_addr: r.read_u32()?,
            eof_bfr: r.read_u32()?,
            epoch: r.read_u32()?,
        };
        let limit = w.cur.map_or(0, |d| d.size().max(d.length()));
        if w.done > limit {
            return Err(Error::State(alloc::format!(
                "a DMA descriptor walk {} bytes into a {limit}-byte buffer",
                w.done
            )));
        }
        Ok(w)
    }
}

/// Why a walk could not get a descriptor.
enum Halt {
    /// Not running, or a start/stop/reset intervened: nothing to report.
    Idle,
    /// The list has ended.
    Empty,
    /// A descriptor failed its checks; the channel has halted.
    Error,
}

fn read_word(bus: &AddressSpace, addr: u32, attrs: MemAttrs) -> Option<u32> {
    bus.read(u64::from(addr), Width::U32, attrs)
        .ok()
        .map(|v| v as u32)
}

/// The descriptor in use, fetching (and checking) the next one if none is.
fn ensure(
    walker: &Mutex<Walker>,
    bus: &AddressSpace,
    attrs: MemAttrs,
    rules: &Rules,
    receive: bool,
) -> core::result::Result<(Dscr, u32), Halt> {
    // At most two fetches: a restart's re-read of DW2, then the descriptor.
    for _ in 0..2 {
        let (addr, reread, epoch) = {
            let w = walker.lock();
            if !w.running {
                return Err(Halt::Idle);
            }
            if let Some(d) = w.cur {
                return Ok((d, w.epoch));
            }
            let reread = (w.next == 0 && w.restart && w.last != 0).then_some(w.last);
            (w.next, reread, w.epoch)
        };
        if addr == 0 {
            let Some(last) = reread else {
                return Err(Halt::Empty);
            };
            let next = read_word(bus, last.wrapping_add(8), attrs).unwrap_or(0);
            let mut w = walker.lock();
            if w.epoch != epoch {
                return Err(Halt::Idle);
            }
            w.restart = false;
            w.next = next;
            if next == 0 {
                return Err(Halt::Empty);
            }
            continue;
        }
        let words = [0u32, 4, 8].map(|o| read_word(bus, addr.wrapping_add(o), attrs));
        let d = match words {
            [Some(dw0), Some(buf), Some(next)] => Dscr {
                addr,
                dw0,
                buf,
                next,
            },
            _ => Dscr::default(),
        };
        let ok = d.addr != 0
            && (!rules.check_owner || d.dw0 & OWNER != 0)
            && (rules.buffer_ok)(d.buf)
            && (!receive || d.size() != 0);
        let mut w = walker.lock();
        if w.epoch != epoch {
            return Err(Halt::Idle);
        }
        if !ok {
            w.running = false;
            return Err(Halt::Error);
        }
        w.cur = Some(d);
        w.done = 0;
        w.last = addr;
        return Ok((d, w.epoch));
    }
    Err(Halt::Empty)
}

/// Store `data` through the receive list, closing the descriptor the last
/// byte lands in with EOF if `eof`. Returns the bytes accepted and the
/// causes raised. Call with no lock held.
pub(crate) fn receive(
    walker: &Mutex<Walker>,
    bus: &AddressSpace,
    attrs: MemAttrs,
    rules: &Rules,
    data: &[u8],
    eof: bool,
) -> (usize, u32) {
    let mut off = 0usize;
    let mut causes = 0u32;
    let mut eof_placed = !eof;
    while off < data.len() || !eof_placed {
        let (d, epoch) = match ensure(walker, bus, attrs, rules, true) {
            Ok(x) => x,
            Err(Halt::Idle) => break,
            Err(Halt::Empty) => {
                causes |= cause::DSCR_EMPTY;
                break;
            }
            Err(Halt::Error) => {
                causes |= cause::DSCR_ERR;
                break;
            }
        };
        // Reserve this descriptor's share.
        let (dest, n, finished, with_eof, filled) = {
            let mut w = walker.lock();
            if w.epoch != epoch {
                break;
            }
            let room = d.size().saturating_sub(w.done) as usize;
            let n = room.min(data.len() - off);
            let dest = d.buf.wrapping_add(w.done);
            w.done += n as u32;
            let at_end = off + n == data.len();
            let with_eof = eof && at_end;
            let finished = w.done == d.size() || with_eof;
            let filled = w.done;
            if finished {
                w.cur = None;
                w.next = d.next;
                w.prev = d.addr;
                if with_eof {
                    w.eof_addr = d.addr;
                    w.eof_bfr = d.buf;
                }
            }
            (dest, n, finished, with_eof, filled)
        };
        if n > 0 {
            // A fault drops the bytes; the descriptor still counts them.
            let _ = bus.write_bytes(u64::from(dest), &data[off..off + n], attrs);
        }
        off += n;
        if finished {
            let dw0 = (d.dw0 & FIELD) | (filled << 12) | if with_eof { SUC_EOF } else { 0 };
            let _ = bus.write(u64::from(d.addr), Width::U32, u64::from(dw0), attrs);
            causes |= cause::DONE;
            if with_eof {
                causes |= cause::EOF;
                eof_placed = true;
            }
        }
    }
    (off, causes)
}

/// Take up to `max` bytes from the transmit list, stopping after a
/// descriptor with EOF. Returns the bytes, whether they end at an EOF, and
/// the causes raised. Call with no lock held.
pub(crate) fn transmit(
    walker: &Mutex<Walker>,
    bus: &AddressSpace,
    attrs: MemAttrs,
    rules: &Rules,
    max: usize,
) -> (Vec<u8>, bool, u32) {
    let mut out = Vec::new();
    let mut causes = 0u32;
    let mut hops = 0u32;
    while out.len() < max {
        let (d, epoch) = match ensure(walker, bus, attrs, rules, false) {
            Ok(x) => x,
            Err(Halt::Error) => {
                causes |= cause::DSCR_ERR;
                break;
            }
            Err(_) => break,
        };
        let (src, n, finished) = {
            let mut w = walker.lock();
            if w.epoch != epoch {
                break;
            }
            let left = d.length().saturating_sub(w.done) as usize;
            let n = left.min(max - out.len());
            let src = d.buf.wrapping_add(w.done);
            w.done += n as u32;
            let finished = w.done >= d.length();
            if finished {
                w.cur = None;
                w.next = d.next;
                w.prev = d.addr;
                if d.dw0 & SUC_EOF != 0 {
                    w.eof_addr = d.addr;
                    w.eof_bfr = d.buf;
                }
            }
            (src, n, finished)
        };
        if n > 0 {
            let start = out.len();
            out.resize(start + n, 0);
            let _ = bus.read_bytes(u64::from(src), &mut out[start..], attrs);
            hops = 0;
        } else {
            hops += 1;
        }
        if finished {
            if rules.write_back {
                let dw0 = d.dw0 & !OWNER;
                let _ = bus.write(u64::from(d.addr), Width::U32, u64::from(dw0), attrs);
            }
            causes |= cause::DONE;
            if d.dw0 & SUC_EOF != 0 {
                causes |= cause::EOF | cause::TOTAL_EOF;
                return (out, true, causes);
            }
        }
        if hops >= EMPTY_HOPS {
            break;
        }
    }
    (out, false, causes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::{RamStore, Region};
    use alloc::sync::Arc;

    use crate::core::sync::LockRank;

    fn bus() -> AddressSpace {
        let space = AddressSpace::new("mem", 32);
        let ram = Arc::new(RamStore::new(0x1000));
        space
            .topology()
            .map(Region::ram("ram", ram), 0x1000)
            .unwrap();
        space
    }

    fn put(bus: &AddressSpace, addr: u32, v: u32) {
        bus.write(u64::from(addr), Width::U32, u64::from(v), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn get(bus: &AddressSpace, addr: u32) -> u32 {
        bus.read(u64::from(addr), Width::U32, MemAttrs::DEFAULT)
            .unwrap() as u32
    }

    const RULES: Rules = Rules {
        check_owner: true,
        buffer_ok: any_buffer,
        write_back: true,
    };

    #[test]
    fn a_receive_fills_descriptors_and_closes_the_last_with_eof() {
        let b = bus();
        // Two 4-byte buffers.
        put(&b, 0x1000, OWNER | 4);
        put(&b, 0x1004, 0x1100);
        put(&b, 0x1008, 0x1010);
        put(&b, 0x1010, OWNER | 4);
        put(&b, 0x1014, 0x1104);
        put(&b, 0x1018, 0);
        let w = Mutex::with_rank(LockRank::DEVICE, Walker::default());
        w.lock().start(0x1000);
        let (n, c) = receive(&w, &b, MemAttrs::DEFAULT, &RULES, &[1, 2, 3, 4, 5, 6], true);
        assert_eq!(n, 6);
        assert_eq!(c, cause::DONE | cause::EOF);
        assert_eq!(get(&b, 0x1000), (4 << 12) | 4, "owner cleared, full");
        assert_eq!(get(&b, 0x1010), SUC_EOF | (2 << 12) | 4, "two bytes, EOF");
        assert_eq!(get(&b, 0x1100), 0x0403_0201);
        assert_eq!(get(&b, 0x1104) & 0xffff, 0x0605);
        assert_eq!(w.lock().eof_addr, 0x1010);
        let (n, c) = receive(&w, &b, MemAttrs::DEFAULT, &RULES, &[7], false);
        assert_eq!((n, c), (0, cause::DSCR_EMPTY));
        // A restart re-reads the last descriptor's DW2.
        put(&b, 0x1020, OWNER | 8);
        put(&b, 0x1024, 0x1108);
        put(&b, 0x1018, 0x1020);
        w.lock().restart();
        let (n, _) = receive(&w, &b, MemAttrs::DEFAULT, &RULES, &[7], false);
        assert_eq!(n, 1);
        assert_eq!(get(&b, 0x1108) & 0xff, 7);
    }

    #[test]
    fn a_cpu_owned_descriptor_is_an_error_and_halts() {
        let b = bus();
        put(&b, 0x1000, 4);
        let w = Mutex::with_rank(LockRank::DEVICE, Walker::default());
        w.lock().start(0x1000);
        let (n, c) = receive(&w, &b, MemAttrs::DEFAULT, &RULES, &[1], false);
        assert_eq!((n, c), (0, cause::DSCR_ERR));
        assert!(!w.lock().running);
    }

    #[test]
    fn a_transmit_stops_at_eof_and_writes_back() {
        let b = bus();
        put(&b, 0x1000, OWNER | (3 << 12) | 4);
        put(&b, 0x1004, 0x1100);
        put(&b, 0x1008, 0x1010);
        put(&b, 0x1010, OWNER | SUC_EOF | (2 << 12) | 4);
        put(&b, 0x1014, 0x1104);
        put(&b, 0x1018, 0);
        put(&b, 0x1100, 0x0403_0201);
        put(&b, 0x1104, 0x0807_0605);
        let w = Mutex::with_rank(LockRank::DEVICE, Walker::default());
        w.lock().start(0x1000);
        let (d, eof, c) = transmit(&w, &b, MemAttrs::DEFAULT, &RULES, 2);
        assert_eq!((d, eof, c), (alloc::vec![1, 2], false, 0));
        let (d, eof, c) = transmit(&w, &b, MemAttrs::DEFAULT, &RULES, 100);
        assert_eq!(d, alloc::vec![3, 5, 6]);
        assert!(eof);
        assert_eq!(c, cause::DONE | cause::EOF | cause::TOTAL_EOF);
        assert_eq!(get(&b, 0x1000) & OWNER, 0);
        assert_eq!(get(&b, 0x1010) & OWNER, 0);
        let (d, eof, _) = transmit(&w, &b, MemAttrs::DEFAULT, &RULES, 100);
        assert!(d.is_empty() && !eof, "the list has ended");
    }
}
