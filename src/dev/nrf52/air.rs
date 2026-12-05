//! The air an [`nrf.radio`](super::radio) is on: the embedder's end of the
//! RADIO, through the record/replay seam and nowhere else.
//!
//! # What crosses here
//!
//! ```text
//!   embedder                 seam (core::record)                 RADIO
//!   ────────                 ───────────────────                 ─────
//!   Injection::encode ─► Recorder::post
//!                              │  (a round boundary at t)
//!                              ▼
//!        (t, "nrf-radio:radio", packets) ─► sink ─► the air queue ─► RX
//!                              │
//!                         the recording       Air::poll ◄─ Transmission ◄─ TX
//!                                             Air::heard ◄─ Reception  ◄─ RX
//! ```
//!
//! **Packets in, packets out, and only the packets in are recorded.** A
//! peer's packet — a scan request, a `CONNECT_IND`, a central's data PDU — is
//! input the simulation did not choose, at a moment it did not choose, so it
//! is an [`InputEvent`](crate::core::record::InputEvent) like a keystroke
//! (`CLAUDE.md`: "any non-deterministic input crossing into the machine goes
//! through the record/replay seam"). What the radio transmits is derived from
//! machine state, so it is machine output, handed to whoever plays the peer
//! by [`Air::poll`] and not logged.
//!
//! # How an injected packet is timed
//!
//! A payload is delivered at the top of a scheduling round; the radio is
//! brought up to that instant ([`periph::Shared::input`](super::periph::Shared::input))
//! and every packet in it is put **on the air** there. A packet on the air
//! waits for a receiver: the first time the radio is in `RX` with nothing
//! coming in, on the packet's frequency and data rate, listening for its
//! address on an enabled logical address, the packet's preamble starts at
//! that tick — at once if the radio was already listening when it arrived.
//! So a peer that answers what it heard need not hit the 150 µs turnaround to
//! the nanosecond, which the scheduler's round boundaries could not promise:
//! it posts its answer before the turnaround is over and the radio, whose
//! `READY` the TIFS logic placed exactly, hears it starting there. A packet
//! no receiver takes stays on the air — up to
//! [`AIR_QUEUE`](super::radio::AIR_QUEUE) of them, oldest dropped first.
//!
//! What the embedder does have to do is get its answer posted *before* the
//! turnaround is over, and it can only post between scheduling rounds:
//! `Machine::run_until` does not cut a round, so a peer that answers within
//! TIFS runs the machine at a quantum shorter than 150 µs
//! (`RealizeOptions::scheduler.quantum`; `tests/nrf52_radio.rs` uses 10 µs).
//! At the default 1 ms quantum its answer is simply late, as a peer's would
//! be that answered a millisecond after the packet — which an advertiser,
//! whose firmware decides how long it listens, may well tolerate.
//!
//! The queue is radio state and is in the radio's snapshot, so a rewind puts
//! back what was on the air at its target and the recorder re-delivers what
//! came after: the door itself queues nothing and needs no rewind hook.
//!
//! # The payload
//!
//! One payload carries one or more packets ([`Injection::encode_all`]), each:
//!
//! | Bytes | |
//! | --- | --- |
//! | 1 | flags: bit 0 corrupt the CRC, bit 1 2 Mbit/s, bit 2 an explicit CRC follows the PDU |
//! | 2 | frequency in MHz, little-endian (2402 for BLE channel 37) |
//! | 1 | address length in bytes, 3 to 5 |
//! | that | the address, least significant byte first (`D6 BE 89 8E` for BLE advertising) |
//! | 1 | RSSI, as `RSSISAMPLE` would read it (−dBm) |
//! | 2 | PDU length, little-endian |
//! | that | the PDU: the on-air bits after the address, first bit in bit 0 — for BLE, the header, length and payload bytes |
//! | 4 | the CRC, little-endian (only with flag bit 2) |
//!
//! Without an explicit CRC the packet carries the right one for the receiving
//! radio's `CRCPOLY`/`CRCINIT`; flag bit 0 flips its lowest bit. A payload
//! that does not parse is cut off at the first packet that does not, which a
//! replay repeats exactly.
//!
//! # Without a recorder
//!
//! The door is opened by every radio, but packets reach the machine only by
//! [`Recorder::post`](crate::core::record::Recorder::post) on [`channel`]: an
//! embedder that wants to transmit to the radio runs the machine with a
//! recorder (`Recorder::recording()` costs a log), registering [`sink`], or
//! lets the seal wire it. There is no second, unrecorded path.

use alloc::collections::VecDeque;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec::Vec;
use core::fmt;

use crate::core::error::Result;
use crate::core::hosts::{HostKind, HostObjects};
use crate::core::props::Props;
use crate::core::record::{Channel, FnSink, InputSink};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::nrf52::periph::Shared;
use crate::dev::nrf52::radio::Radio;

/// The air a radio is on when its machine file does not say.
pub const DEFAULT_AIR: &str = "radio";

/// The kind an air door is filed under in a build's [`HostObjects`].
pub const KIND: HostKind = HostKind::door("nrf-radio", make_sink);

/// How many transmissions and receptions the door keeps for the embedder
/// before dropping the oldest.
pub const OUTBOX: usize = 256;

/// Flag: flip the CRC's lowest bit.
pub const FLAG_CORRUPT: u8 = 1;
/// Flag: 2 Mbit/s.
pub const FLAG_2MBIT: u8 = 2;
/// Flag: an explicit CRC follows the PDU.
pub const FLAG_CRC: u8 = 4;

/// The air door `name` in `hosts`, creating it on first mention: the
/// embedder's side.
///
/// # Errors
///
/// [`crate::Error::Config`] if another kind of host object holds the name, or
/// the table is sealed onto a recorder with no channel for it.
pub fn open(hosts: &HostObjects, name: &str) -> Result<Arc<Air>> {
    hosts.open(KIND, name, Air::new)
}

/// The air door `name` in the build `props` belong to: the radio's side,
/// called from `new(props)`. A `Props` of no build gets a private door.
///
/// # Errors
///
/// As [`open`].
pub fn attach(props: &Props, name: &str) -> Result<Arc<Air>> {
    props.host(KIND, name, Air::new)
}

/// The air door called `name`, if one has been opened.
///
/// # Errors
///
/// As [`open`].
pub fn get(hosts: &HostObjects, name: &str) -> Result<Option<Arc<Air>>> {
    hosts.get(KIND, name)
}

/// Every open name, in order.
#[must_use]
pub fn names(hosts: &HostObjects) -> Vec<String> {
    hosts.names(KIND)
}

/// The record/replay channel the air called `name` is fed through:
/// `nrf-radio:<name>`.
#[must_use]
pub fn channel(name: &str) -> Channel {
    Channel::new(KIND, name)
}

/// The [`InputSink`] that puts a recorded payload's packets on `air`. No
/// rewind hook: the queue is the radio's, in its snapshot.
#[must_use]
pub fn sink(air: &Arc<Air>) -> Arc<dyn InputSink> {
    let air = Arc::clone(air);
    Arc::new(FnSink::new("nrf-radio", move |payload: &[u8]| {
        air.deliver(payload);
    }))
}

fn make_sink(object: &Arc<dyn core::any::Any + Send + Sync>) -> Option<Arc<dyn InputSink>> {
    Some(sink(&Arc::clone(object).downcast::<Air>().ok()?))
}

/// A packet the radio sent, as the embedder sees it.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Transmission {
    /// The radio's 16 MHz tick of the first preamble bit: `start_tick / 16`
    /// µs after the machine started.
    pub start_tick: u64,
    /// The tick of the last bit, which is when `END` was generated.
    pub end_tick: u64,
    /// The carrier, in MHz (`FREQUENCY` with its `MAP`).
    pub frequency_mhz: u16,
    /// `MODE` as `TXEN` sampled it: 3 is BLE 1 Mbit/s, 4 BLE 2 Mbit/s.
    pub mode: u8,
    /// The address, least significant byte first on air: for Bluetooth LE,
    /// the access address.
    pub address: u64,
    /// The address's length in bytes, `BALEN + 1`.
    pub address_len: u8,
    /// The on-air bits between the address and the CRC, first in bit 0 of
    /// byte 0; the last byte is padded with zeros.
    pub pdu: Vec<u8>,
    /// How many bits of [`Transmission::pdu`] are real.
    pub pdu_bits: u32,
    /// The CRC sent.
    pub crc: u32,
    /// Its length in bytes, `CRCCNF.LEN`.
    pub crc_len: u8,
    /// `DATAWHITEIV` when whitening was on.
    pub whitening: Option<u8>,
    /// `TXPOWER`, in dBm.
    pub tx_power: i8,
}

impl Transmission {
    /// The first preamble bit's time since the machine started, in
    /// picoseconds: exact, a tick being 62.5 ns.
    #[must_use]
    pub fn start_picos(&self) -> u64 {
        self.start_tick * 62_500
    }

    /// The last bit's, likewise.
    #[must_use]
    pub fn end_picos(&self) -> u64 {
        self.end_tick * 62_500
    }
}

/// A packet the radio received, as the embedder sees it: so a peer can tell
/// its packet went in, and when.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Reception {
    /// The radio's tick of the first preamble bit.
    pub start_tick: u64,
    /// The tick of the last bit (`END`).
    pub end_tick: u64,
    /// The carrier, in MHz.
    pub frequency_mhz: u16,
    /// The address it came on.
    pub address: u64,
    /// The logical address that matched (`RXMATCH`).
    pub logical: u8,
    /// Whether the CRC checked (`CRCSTATUS`).
    pub crc_ok: bool,
}

/// A packet on the air, as the radio holds it until a receiver takes it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub(super) struct Incoming {
    /// The radio's tick when it went on the air.
    pub at: u64,
    pub frequency_mhz: u16,
    pub two_mbit: bool,
    pub address: u64,
    pub address_len: u8,
    pub pdu: Vec<u8>,
    pub crc: Option<u32>,
    pub corrupt: bool,
    pub rssi: u8,
}

/// The fewest bytes one saved [`Incoming`] takes, for the snapshot reader's
/// claimed-count check.
pub(super) const INCOMING_MIN_BYTES: u64 = 8 + 2 + 1 + 8 + 1 + 8 + 1 + 1 + 1;

impl Incoming {
    pub(super) fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_u64(self.at)?;
        w.write_u16(self.frequency_mhz)?;
        w.write_bool(self.two_mbit)?;
        w.write_u64(self.address)?;
        w.write_u8(self.address_len)?;
        w.write_bytes(&self.pdu)?;
        match self.crc {
            None => w.write_bool(false)?,
            Some(c) => {
                w.write_bool(true)?;
                w.write_u32(c)?;
            }
        }
        w.write_bool(self.corrupt)?;
        w.write_u8(self.rssi)
    }

    pub(super) fn load(r: &mut ChunkReader<'_>) -> Result<Incoming> {
        Ok(Incoming {
            at: r.read_u64()?,
            frequency_mhz: r.read_u16()?,
            two_mbit: r.read_bool()?,
            address: r.read_u64()?,
            address_len: r.read_u8()?,
            pdu: r.read_bytes()?.to_vec(),
            crc: if r.read_bool()? {
                Some(r.read_u32()?)
            } else {
                None
            },
            corrupt: r.read_bool()?,
            rssi: r.read_u8()?,
        })
    }
}

/// One packet for the embedder to put on the air.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Injection<'a> {
    /// The carrier, in MHz.
    pub frequency_mhz: u16,
    /// 2 Mbit/s rather than 1.
    pub two_mbit: bool,
    /// The address, least significant byte first on air.
    pub address: u64,
    /// Its length in bytes, 3 to 5.
    pub address_len: u8,
    /// The on-air bits after the address, as [`Transmission::pdu`] has them.
    pub pdu: &'a [u8],
    /// An explicit CRC; `None` sends the right one.
    pub crc: Option<u32>,
    /// Flip the CRC's lowest bit.
    pub corrupt: bool,
    /// What `RSSISAMPLE` reads while it is received (−dBm).
    pub rssi: u8,
}

impl<'a> Injection<'a> {
    /// A Bluetooth LE 1 Mbit/s packet: `pdu` on `frequency_mhz` with the
    /// 32-bit `access_address`, a good CRC, at −60 dBm.
    #[must_use]
    pub fn ble(frequency_mhz: u16, access_address: u32, pdu: &'a [u8]) -> Injection<'a> {
        Injection {
            frequency_mhz,
            two_mbit: false,
            address: u64::from(access_address),
            address_len: 4,
            pdu,
            crc: None,
            corrupt: false,
            rssi: 60,
        }
    }

    /// Append this packet's wire form to `out`.
    pub fn encode_to(&self, out: &mut Vec<u8>) {
        let mut flags = 0;
        if self.corrupt {
            flags |= FLAG_CORRUPT;
        }
        if self.two_mbit {
            flags |= FLAG_2MBIT;
        }
        if self.crc.is_some() {
            flags |= FLAG_CRC;
        }
        let alen = self.address_len.clamp(3, 5);
        out.push(flags);
        out.extend_from_slice(&self.frequency_mhz.to_le_bytes());
        out.push(alen);
        out.extend_from_slice(&self.address.to_le_bytes()[..usize::from(alen)]);
        out.push(self.rssi);
        let len = self.pdu.len().min(usize::from(u16::MAX));
        out.extend_from_slice(&(len as u16).to_le_bytes());
        out.extend_from_slice(&self.pdu[..len]);
        if let Some(crc) = self.crc {
            out.extend_from_slice(&crc.to_le_bytes());
        }
    }

    /// This packet's wire form on its own.
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::new();
        self.encode_to(&mut out);
        out
    }

    /// Several packets in one payload.
    #[must_use]
    pub fn encode_all(packets: &[Injection<'_>]) -> Vec<u8> {
        let mut out = Vec::new();
        for p in packets {
            p.encode_to(&mut out);
        }
        out
    }
}

/// Parse a payload into packets, stopping at the first that does not parse.
fn decode(mut b: &[u8]) -> Vec<Incoming> {
    fn take<'a>(b: &mut &'a [u8], n: usize) -> Option<&'a [u8]> {
        if b.len() < n {
            return None;
        }
        let (head, tail) = b.split_at(n);
        *b = tail;
        Some(head)
    }
    let mut out = Vec::new();
    loop {
        let Some(packet) = (|| {
            let flags = take(&mut b, 1)?[0];
            let f = take(&mut b, 2)?;
            let frequency_mhz = u16::from_le_bytes([f[0], f[1]]);
            let alen = take(&mut b, 1)?[0];
            if !(3..=5).contains(&alen) {
                return None;
            }
            let mut a = [0u8; 8];
            a[..usize::from(alen)].copy_from_slice(take(&mut b, usize::from(alen))?);
            let rssi = take(&mut b, 1)?[0];
            let l = take(&mut b, 2)?;
            let pdu = take(&mut b, usize::from(u16::from_le_bytes([l[0], l[1]])))?.to_vec();
            let crc = if flags & FLAG_CRC != 0 {
                let c = take(&mut b, 4)?;
                Some(u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            } else {
                None
            };
            Some(Incoming {
                at: 0,
                frequency_mhz,
                two_mbit: flags & FLAG_2MBIT != 0,
                address: u64::from_le_bytes(a),
                address_len: alen,
                pdu,
                crc,
                corrupt: flags & FLAG_CORRUPT != 0,
                rssi,
            })
        })() else {
            return out;
        };
        out.push(packet);
    }
}

#[derive(Debug, Default)]
struct AirState {
    radio: Option<Weak<Shared<Radio>>>,
    sent: VecDeque<Transmission>,
    heard: VecDeque<Reception>,
}

/// One radio's air, at the end of the record/replay seam.
///
/// Shared by name like a character port: the embedder that opens `"radio"`
/// and the radio whose machine file names it hold the same object.
pub struct Air {
    /// [`LockRank::LEAF`]: taken around nothing — [`Air::deliver`] clones the
    /// radio out and lets go before the radio takes its own locks.
    state: Mutex<AirState>,
}

impl fmt::Debug for Air {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut d = f.debug_struct("Air");
        match self.state.try_lock() {
            Some(s) => d
                .field("bound", &s.radio.is_some())
                .field("sent", &s.sent.len())
                .field("heard", &s.heard.len()),
            None => d.field("state", &"<in use>"),
        };
        d.finish()
    }
}

impl Default for Air {
    fn default() -> Air {
        Air::new()
    }
}

impl Air {
    /// An air with no radio on it and nothing sent.
    #[must_use]
    pub fn new() -> Air {
        Air {
            state: Mutex::with_rank(LockRank::LEAF, AirState::default()),
        }
    }

    pub(super) fn bind(&self, radio: Weak<Shared<Radio>>) {
        self.state.lock().radio = Some(radio);
    }

    /// Whether a radio is on this air.
    #[must_use]
    pub fn is_bound(&self) -> bool {
        self.state
            .lock()
            .radio
            .as_ref()
            .is_some_and(|w| w.strong_count() > 0)
    }

    /// The oldest transmission the embedder has not collected.
    #[must_use]
    pub fn poll(&self) -> Option<Transmission> {
        self.state.lock().sent.pop_front()
    }

    /// Every transmission not yet collected, oldest first.
    #[must_use]
    pub fn drain(&self) -> Vec<Transmission> {
        self.state.lock().sent.drain(..).collect()
    }

    /// Every reception not yet collected, oldest first.
    #[must_use]
    pub fn heard(&self) -> Vec<Reception> {
        self.state.lock().heard.drain(..).collect()
    }

    pub(super) fn transmitted(&self, t: Transmission) {
        let mut s = self.state.lock();
        if s.sent.len() == OUTBOX {
            s.sent.pop_front();
        }
        s.sent.push_back(t);
    }

    pub(super) fn received(&self, r: Reception) {
        let mut s = self.state.lock();
        if s.heard.len() == OUTBOX {
            s.heard.pop_front();
        }
        s.heard.push_back(r);
    }

    /// Put a recorded payload's packets on the air. Reached only through
    /// [`sink`].
    fn deliver(&self, payload: &[u8]) {
        let Some(radio) = self.state.lock().radio.as_ref().and_then(Weak::upgrade) else {
            return;
        };
        let packets = decode(payload);
        if packets.is_empty() {
            return;
        }
        radio.input(|p, _ctx| p.arrive(packets));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_injection_round_trips_through_its_wire_form() {
        let pdu = [0x40, 0x06, 1, 2, 3, 4, 5, 6];
        let mut a = Injection::ble(2402, 0x8e89_bed6, &pdu);
        let mut b = a;
        b.two_mbit = true;
        b.crc = Some(0x00ab_cdef);
        b.corrupt = true;
        b.address_len = 5;
        b.address = 0x11_2233_4455;
        a.rssi = 42;
        let wire = Injection::encode_all(&[a, b]);
        let got = decode(&wire);
        assert_eq!(got.len(), 2);
        assert_eq!(got[0].frequency_mhz, 2402);
        assert_eq!(got[0].address, 0x8e89_bed6);
        assert_eq!(got[0].address_len, 4);
        assert_eq!(got[0].pdu, pdu);
        assert_eq!(got[0].rssi, 42);
        assert_eq!(got[0].crc, None);
        assert!(got[1].two_mbit && got[1].corrupt);
        assert_eq!(got[1].crc, Some(0x00ab_cdef));
        assert_eq!(got[1].address, 0x11_2233_4455);
        // A truncated tail is cut off, not guessed.
        assert_eq!(decode(&wire[..wire.len() - 1]).len(), 1);
        assert!(decode(&[0, 0x62, 0x09, 7]).is_empty(), "address length 7");
    }
}
