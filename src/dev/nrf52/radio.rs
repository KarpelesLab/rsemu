//! The nRF52 2.4 GHz RADIO, at packet level (`nrf.radio`; nRF52840 PS v1.1
//! §6.20 "RADIO — 2.4 GHz radio").
//!
//! Everything firmware drives the RADIO through — its tasks, events and
//! shortcuts, the state machine, `PACKETPTR` EasyDMA, `PCNF0`/`PCNF1`, the
//! address registers, the CRC and the timing — modelled at the level of whole
//! packets on a named channel of the air: what goes out is handed to the
//! embedder through an [`Air`] door, what comes in was posted to that door by
//! the embedder, through the record/replay seam. Nothing here models RF:
//! there is no noise, no collision, no sensitivity and no modulation, and a
//! Bluetooth link layer that does not need RF modelling — advertising,
//! scanning, a connection — is exactly what that leaves room for. The bridge
//! to a real host's BLE stack belongs to the embedder ([`air`]).
//!
//! # The state machine
//!
//! Figure 110 and Table 84, with the PS's states as `STATE` reads them:
//! `TXEN` from `DISABLED` ramps up (`TXRU`, 9) to `TXIDLE` (10) and generates
//! `READY`; `START` from there transmits (`TX`, 11) and generates `ADDRESS`,
//! `PAYLOAD` and `END`, returning to `TXIDLE`; `DISABLE` goes through
//! `TXDISABLE` (12) to `DISABLED` (0) and `DISABLED`. The receive side is the
//! same with `RXEN`, `RXRU` (1), `RXIDLE` (2), `RX` (3), `RXDISABLE` (4), plus
//! `CRCOK`/`CRCERROR` with `END`. `STOP` abandons a packet and returns to the
//! idle state. "The RADIO does not prevent a task from being triggered from
//! the wrong state … this may lead to incorrect behaviour": here a task from
//! a state the figure does not start it from is ignored, except `DISABLE`,
//! which from `DISABLED` generates `DISABLED` again — the loop firmware writes
//! (`DISABLE`, then wait for `DISABLED`) must not hang on a radio that was
//! already off.
//!
//! The shortcuts are `SHORTS` bits 0–6 and 8 (`READY_START`, `END_DISABLE`,
//! `DISABLED_TXEN`, `DISABLED_RXEN`, `ADDRESS_RSSISTART`, `END_START`,
//! `ADDRESS_BCSTART`, `DISABLED_RSSISTOP`) and the nRF52840's 18 and 19
//! (`TXREADY_START`, `RXREADY_START`); `TXREADY`/`RXREADY` are generated with
//! `READY`.
//!
//! # Timing
//!
//! One tick of the object's clock domain is one 16 MHz cycle (`clock = hfclk
//! / 4`), as for the other nRF52 blocks. From §6.20.15.8, "Radio timing":
//! `tTXEN`/`tRXEN` 140 µs, or 40 µs with `MODECNF0.RU` = Fast; `tTXDIS` 6 µs
//! at 1 Mbit/s and 4 µs at 2 Mbit/s; `tRXDIS` 0. A packet takes its bits at
//! 1 µs each (16 ticks) in the 1 Mbit/s modes and 0.5 µs (8 ticks) in the
//! 2 Mbit/s ones (`MODE` 1 and 4): preamble (`PCNF0.PLEN`: 8, 16, 32 or 80
//! bits), address (`PCNF1.BALEN` + 1 bytes), `S0`/`LENGTH`/`S1`, payload and
//! static add-on, CRC. `ADDRESS` is generated when the address has been sent
//! or received, `PAYLOAD` when the payload has, `END` with the last bit.
//! `MODE` is sampled at `TXEN`/`RXEN` ("The MODE register is double-buffered
//! and sampled at the TXEN or RXEN task") and `PACKETPTR` at `START`.
//!
//! The long-range and IEEE 802.15.4 modes are not modelled: a packet in one of
//! them is timed as 1 Mbit/s with the configured preamble, and `PHYEND`, the
//! code indicator, energy detection and CCA are never generated. The bit
//! counter is not modelled either: `BCSTART` starts nothing and `BCMATCH` is
//! never generated.
//!
//! ## TIFS
//!
//! §6.20.9: "the TIFS duration starts after the last bit on air (just before
//! the END event), and elapses with first bit being transmitted on air (just
//! after READY event)" and "TIFS is only enforced if END_DISABLE and
//! DISABLED_TXEN or END_DISABLE and DISABLED_RXEN shortcuts are enabled",
//! with the default ramp-up (of `MODECNF0.RU` = Fast the PS says "When enabled, TIFS is not
//! enforced by hardware"). So when a packet ends with those shortcuts set and
//! the default ramp-up, the `READY` of the turnaround that follows is put at
//! exactly `TIFS` µs after the packet's last bit, whatever the disable and
//! ramp-up would have taken. With `READY_START` that is where the next
//! packet's first bit goes out — or, receiving, where the radio starts
//! listening for the peer's.
//!
//! # Packets in RAM and on the air
//!
//! §6.20.1 and §6.20.13: in RAM a packet is `S0` (`PCNF0.S0LEN` bytes),
//! `LENGTH` (`LFLEN` bits in a byte, or two), `S1` (`S1LEN` bits, present when
//! `S1LEN` > 0 or `S1INCL` = Include), then the payload. "If any of these
//! fields are configured to be less than 8 bits long, the least significant
//! bits of the fields are used." The payload is `LENGTH` bytes (less the CRC
//! when `PCNF0.CRCINC` says `LENGTH` counts it) plus `PCNF1.STATLEN`,
//! "truncated at MAXLEN" — "The packet's LENGTH field will not be altered
//! when the payload is truncated. The RADIO will calculate CRC as if the
//! packet length is equal to MAXLEN", and `PDUSTAT` says so.
//!
//! On the air the fields are packed bit after bit, each least significant bit
//! first unless `PCNF1.ENDIAN` is Big; the **PDU** this module hands the
//! embedder is that bit stream from `S0` to the end of the payload, eight bits
//! to a byte with the first bit on air in bit 0 — for Bluetooth LE's
//! `S0LEN = 1, LFLEN = 8, S1LEN = 0`, exactly the header, length and payload
//! bytes the Core Specification writes. The address is `BASEn` "truncated from
//! the least significant byte if the BALEN is less than 4" with `PREFIXn.APn`
//! above it, sent least significant byte first (Table 83 maps logical address
//! 0 to `BASE0`/`AP0` and 1–7 to `BASE1`/`AP1`–`AP7`).
//!
//! The CRC is Figure 109's: `CRCCNF.LEN` bytes, the register preset to
//! `CRCINIT`, the packet "clocked in serially" — the address too unless
//! `CRCCNF.SKIPADDR` — through the polynomial in `CRCPOLY`, whose bit 0 "is
//! hard-wired internally to 1", and sent most significant bit first. With
//! `LEN` = 0 there is no CRC and every received packet counts as good.
//!
//! **Whitening** is not applied to the bits: both ends of a packet-level link
//! are taken to whiten alike, which for Bluetooth LE they do by the channel.
//! What the transmitter was set to is in each [`Transmission`] so an embedder
//! can check it.
//!
//! **Device address match** (§6.20.10) is modelled: with any `DACNF.ENA` bit
//! set, a received packet's first six payload bytes and `S0` bit 6 (TxAdd) are
//! compared with `DAB[n]`/`DAP[n]`/`DACNF.TXADD[n]`, and `DEVMATCH` with `DAI`,
//! or `DEVMISS`, is generated with `PAYLOAD`.
//!
//! # EasyDMA, and the CCM beside it
//!
//! A packet to transmit is read from `PACKETPTR` when its address has gone
//! out, and a received one is written there when its address has come in —
//! not bit by bit. Firmware sees the same bytes at `END` either way, and it is
//! what lets the [CCM](super::ccm) encrypt "on the fly" from the `READY` event
//! (§6.4.5, Figure 33) and decrypt from `ADDRESS` (§6.4.6, Figure 35) with
//! its whole-packet model: the ciphertext is in RAM before the radio reads it,
//! and the received packet is in RAM before `ADDRESS` reaches the CCM's
//! `CRYPT`. A `PACKETPTR` outside the Data RAM moves no bytes, as for every
//! EasyDMA block here ([`super::periph`]); a transmitted packet then reads as
//! zeros.
//!
//! # The air
//!
//! [`air`] has the door: what an [`Air`] receives, what it hands out, how an
//! injected packet is timed, and why that goes through `core::record`.
//!
//! Sources: Nordic nRF52840 Product Specification v1.1 §6.20 (quoted above;
//! the nRF52832's RADIO is the same block without the long-range and
//! 802.15.4 modes, which are not modelled here); offsets, field positions and
//! reset values from Nordic's MDK `nrf52.svd` and `nrf52840.svd` (nrfx 2.0.0,
//! BSD-3-Clause, © Nordic Semiconductor ASA). No emulator source of any
//! licence was consulted.

use alloc::collections::VecDeque;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::nrf52::air::{self, Air, Incoming, Reception, Transmission};
use crate::dev::nrf52::periph::{self, Block, COMMON_PROPERTIES, Ctx, Peripheral, Shared};
use crate::machine::validate::PropSchema;

const CLASS_NAME: &str = "nrf.radio";
const STATE_VERSION: u32 = 1;

// Tasks.
const TXEN: u32 = 0x000;
const RXEN: u32 = 0x004;
const START: u32 = 0x008;
const STOP: u32 = 0x00c;
const DISABLE: u32 = 0x010;
const RSSISTART: u32 = 0x014;
const RSSISTOP: u32 = 0x018;
const BCSTART: u32 = 0x01c;
const BCSTOP: u32 = 0x020;
// Events.
const READY: u32 = 0x100;
const ADDRESS: u32 = 0x104;
const PAYLOAD: u32 = 0x108;
const END: u32 = 0x10c;
const DISABLED: u32 = 0x110;
const DEVMATCH: u32 = 0x114;
const DEVMISS: u32 = 0x118;
const RSSIEND: u32 = 0x11c;
const CRCOK: u32 = 0x130;
const CRCERROR: u32 = 0x134;
const TXREADY: u32 = 0x154;
const RXREADY: u32 = 0x158;
// Registers.
const CRCSTATUS: u32 = 0x400;
const RXMATCH: u32 = 0x408;
const RXCRC: u32 = 0x40c;
const DAI: u32 = 0x410;
const PDUSTAT: u32 = 0x414;
const PACKETPTR: u32 = 0x504;
const FREQUENCY: u32 = 0x508;
const TXPOWER: u32 = 0x50c;
const MODE: u32 = 0x510;
const PCNF0: u32 = 0x514;
const PCNF1: u32 = 0x518;
const BASE0: u32 = 0x51c;
const BASE1: u32 = 0x520;
const PREFIX0: u32 = 0x524;
const PREFIX1: u32 = 0x528;
const TXADDRESS: u32 = 0x52c;
const RXADDRESSES: u32 = 0x530;
const CRCCNF: u32 = 0x534;
const CRCPOLY: u32 = 0x538;
const CRCINIT: u32 = 0x53c;
const TIFS: u32 = 0x544;
const RSSISAMPLE: u32 = 0x548;
const STATE: u32 = 0x550;
const DATAWHITEIV: u32 = 0x554;
const BCC: u32 = 0x560;
const DAB: u32 = 0x600;
const DAP: u32 = 0x620;
const DACNF: u32 = 0x640;
const MODECNF0: u32 = 0x650;
const POWER: u32 = 0xffc;

/// The plain read/write registers: offset, writable bits, reset value.
const CONFIG: &[(u32, u32, u32)] = &[
    (PACKETPTR, !0, 0),
    (FREQUENCY, 0x17f, 2),
    (TXPOWER, 0xff, 0),
    (MODE, 0xf, 0),
    (PCNF0, 0x67df_010f, 0),
    (PCNF1, 0x0307_ffff, 0),
    (BASE0, !0, 0),
    (BASE1, !0, 0),
    (PREFIX0, !0, 0),
    (PREFIX1, !0, 0),
    (TXADDRESS, 7, 0),
    (RXADDRESSES, 0xff, 0),
    (CRCCNF, 0x303, 0),
    (CRCPOLY, 0x00ff_ffff, 0),
    (CRCINIT, 0x00ff_ffff, 0),
    (TIFS, 0x3ff, 0),
    (DATAWHITEIV, 0x7f, 0x40),
    (BCC, !0, 0),
    (DAB, !0, 0),
    (DAB + 4, !0, 0),
    (DAB + 8, !0, 0),
    (DAB + 12, !0, 0),
    (DAB + 16, !0, 0),
    (DAB + 20, !0, 0),
    (DAB + 24, !0, 0),
    (DAB + 28, !0, 0),
    (DAP, 0xffff, 0),
    (DAP + 4, 0xffff, 0),
    (DAP + 8, 0xffff, 0),
    (DAP + 12, 0xffff, 0),
    (DAP + 16, 0xffff, 0),
    (DAP + 20, 0xffff, 0),
    (DAP + 24, 0xffff, 0),
    (DAP + 28, 0xffff, 0),
    (DACNF, 0xffff, 0),
    (MODECNF0, 0x301, 0x200),
    (POWER, 1, 1),
];

fn config_index(offset: u32) -> Option<usize> {
    CONFIG.iter().position(|(o, _, _)| *o == offset)
}

/// `STATE` values (§6.20.14.61).
mod st {
    pub(super) const DISABLED: u8 = 0;
    pub(super) const RXRU: u8 = 1;
    pub(super) const RXIDLE: u8 = 2;
    pub(super) const RX: u8 = 3;
    pub(super) const TXRU: u8 = 9;
    pub(super) const TXIDLE: u8 = 10;
    pub(super) const TX: u8 = 11;
    pub(super) const TXDISABLE: u8 = 12;
}

/// Ticks of 16 MHz in a microsecond.
const US: u64 = 16;
/// `tTXEN`, `tRXEN` (default ramp-up).
const RAMP: u64 = 140 * US;
/// `tTXEN,FAST`, `tRXEN,FAST`.
const RAMP_FAST: u64 = 40 * US;

/// How many injected packets wait on the air for a receiver before the
/// oldest is dropped.
pub const AIR_QUEUE: usize = 32;

/// What the radio will do next, and when.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Step {
    Ready,
    Address,
    Payload,
    End,
    Disabled,
}

impl Step {
    fn code(self) -> u8 {
        self as u8
    }

    fn from_code(code: u8) -> Option<Step> {
        Some(match code {
            0 => Step::Ready,
            1 => Step::Address,
            2 => Step::Payload,
            3 => Step::End,
            4 => Step::Disabled,
            _ => return None,
        })
    }
}

/// The packet on the air, from `START` to `END`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct Flight {
    tx: bool,
    /// Tick of the first preamble bit.
    start: u64,
    /// `PACKETPTR` as `START` sampled it.
    ptr: u32,
    /// A received packet, until its address is in.
    incoming: Option<Incoming>,
    // Known once the address has passed.
    pdu: Vec<u8>,
    pdu_bits: u32,
    crc: u32,
    crc_ok: bool,
    address: u64,
    logical: u8,
    rssi: u8,
    /// `DEVMATCH` index, `DEVMISS` (`0xff`), or matching off (`0xfe`).
    devmatch: u8,
    pdustat: bool,
}

/// [`Flight::start`] of a receiver that has heard nothing yet.
const LISTENING: u64 = u64::MAX;

const DEV_MISS: u8 = 0xff;
const DEV_OFF: u8 = 0xfe;

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    regs: [u32; CONFIG.len()],
    state: u8,
    tick: u64,
    step: Option<(u64, Step)>,
    /// `MODE`, as `TXEN`/`RXEN` sampled it.
    mode: u32,
    flight: Option<Flight>,
    crcstatus: u32,
    rxmatch: u32,
    rxcrc: u32,
    dai: u32,
    pdustat: u32,
    rssisample: u32,
    /// The RSSI of the last packet heard.
    rssi: u8,
    /// The last bit of the last packet, for TIFS.
    last_end: u64,
    /// The next `TXEN`/`RXEN` is a turnaround TIFS times.
    tifs_armed: bool,
    /// Injected packets no receiver has taken yet.
    air: VecDeque<Incoming>,
}

impl State {
    fn new() -> State {
        State {
            regs: core::array::from_fn(|i| CONFIG[i].2),
            state: st::DISABLED,
            tick: 0,
            step: None,
            mode: 0,
            flight: None,
            crcstatus: 0,
            rxmatch: 0,
            rxcrc: 0,
            dai: 0,
            pdustat: 0,
            rssisample: 0,
            rssi: 0,
            last_end: 0,
            tifs_armed: false,
            air: VecDeque::new(),
        }
    }

    fn reg(&self, offset: u32) -> u32 {
        config_index(offset).map_or(0, |i| self.regs[i])
    }

    fn cfg(&self) -> Config {
        Config::of(self)
    }
}

/// The packet format and timing as the registers stand.
#[derive(Debug, Clone, Copy)]
struct Config {
    s0_bytes: u32,
    lflen: u32,
    s1len: u32,
    s1_ram: u32,
    preamble_bits: u64,
    balen: u32,
    crcinc: bool,
    maxlen: u32,
    statlen: u32,
    big: bool,
    crc_len: u32,
    skipaddr: bool,
    poly: u32,
    init: u32,
    bit_ticks: u64,
    freq_mhz: u16,
    two_mbit: bool,
}

impl Config {
    fn of(s: &State) -> Config {
        let p0 = s.reg(PCNF0);
        let p1 = s.reg(PCNF1);
        let s1len = (p0 >> 16) & 0xf;
        let s1incl = (p0 >> 20) & 1 != 0;
        let crccnf = s.reg(CRCCNF);
        let freq = s.reg(FREQUENCY);
        let two_mbit = matches!(s.mode, 1 | 4);
        Config {
            s0_bytes: (p0 >> 8) & 1,
            lflen: p0 & 0xf,
            s1len,
            s1_ram: if s1len > 0 { s1len.div_ceil(8) } else { u32::from(s1incl) },
            preamble_bits: match (p0 >> 24) & 3 {
                0 => 8,
                1 => 16,
                2 => 32,
                _ => 80,
            },
            balen: ((p1 >> 16) & 7).clamp(2, 4),
            crcinc: (p0 >> 26) & 1 != 0,
            maxlen: p1 & 0xff,
            statlen: (p1 >> 8) & 0xff,
            big: (p1 >> 24) & 1 != 0,
            crc_len: crccnf & 3,
            skipaddr: (crccnf >> 8) & 3 != 0,
            poly: s.reg(CRCPOLY) | 1,
            init: s.reg(CRCINIT),
            bit_ticks: if two_mbit { US / 2 } else { US },
            freq_mhz: if freq & 0x100 != 0 { 2360 } else { 2400 } + (freq & 0x7f) as u16,
            two_mbit,
        }
    }

    fn header_ram(&self) -> u32 {
        self.s0_bytes + self.lflen.div_ceil(8) + self.s1_ram
    }

    fn address_bytes(&self) -> u32 {
        self.balen + 1
    }

    /// Ticks from the first preamble bit to the end of the address.
    fn address_ticks(&self) -> u64 {
        (self.preamble_bits + 8 * u64::from(self.address_bytes())) * self.bit_ticks
    }

    /// The payload a `LENGTH` asks for, and what `MAXLEN` lets through.
    fn payload(&self, length: u32) -> (u32, u32) {
        let length = if self.crcinc {
            length.saturating_sub(self.crc_len)
        } else {
            length
        };
        let wanted = length + self.statlen;
        (wanted, wanted.min(self.maxlen))
    }
}

/// Logical address `n` as a number, least significant byte first on air.
fn logical_address(s: &State, n: u32, balen: u32) -> u64 {
    let base = if n == 0 { s.reg(BASE0) } else { s.reg(BASE1) };
    let prefixes = if n < 4 { s.reg(PREFIX0) } else { s.reg(PREFIX1) };
    let prefix = (prefixes >> (8 * (n % 4))) & 0xff;
    (u64::from(prefix) << (8 * balen)) | u64::from(base >> (8 * (4 - balen)))
}

/// A bit stream, first bit on air in bit 0 of byte 0.
#[derive(Debug, Default)]
struct Bits {
    bytes: Vec<u8>,
    len: u32,
}

impl Bits {
    fn push(&mut self, bit: bool) {
        if self.len.is_multiple_of(8) {
            self.bytes.push(0);
        }
        if bit {
            *self.bytes.last_mut().expect("pushed") |= 1 << (self.len % 8);
        }
        self.len += 1;
    }

    /// The low `n` bits of `value`, least or most significant first.
    fn put(&mut self, value: u64, n: u32, big: bool) {
        for i in 0..n {
            let bit = if big { n - 1 - i } else { i };
            self.push((value >> bit) & 1 != 0);
        }
    }
}

/// Reading a bit stream the same way. Past the end reads zeros and says so.
struct BitReader<'a> {
    bytes: &'a [u8],
    pos: u32,
    short: bool,
}

impl BitReader<'_> {
    fn take(&mut self, n: u32, big: bool) -> u64 {
        let mut v = 0u64;
        for i in 0..n {
            let byte = self.bytes.get((self.pos / 8) as usize).copied();
            let bit = match byte {
                Some(b) => (b >> (self.pos % 8)) & 1 != 0,
                None => {
                    self.short = true;
                    false
                }
            };
            self.pos += 1;
            if bit {
                v |= 1 << (if big { n - 1 - i } else { i });
            }
        }
        v
    }
}

/// The CRC of Figure 109 over the address (unless skipped) and `pdu`'s first
/// `bits` bits.
fn crc(cfg: &Config, address: u64, pdu: &[u8], bits: u32) -> u32 {
    if cfg.crc_len == 0 {
        return 0;
    }
    let n = 8 * cfg.crc_len;
    let mask = (1u32 << n) - 1;
    let top = 1u32 << (n - 1);
    let mut c = cfg.init & mask;
    let mut clock = |bit: bool| {
        let feedback = (c & top != 0) ^ bit;
        c = (c << 1) & mask;
        if feedback {
            c ^= cfg.poly & mask;
        }
    };
    if !cfg.skipaddr {
        for i in 0..8 * cfg.address_bytes() {
            clock((address >> i) & 1 != 0);
        }
    }
    for i in 0..bits {
        clock((pdu[(i / 8) as usize] >> (i % 8)) & 1 != 0);
    }
    c
}

/// An nRF52 RADIO.
#[derive(Debug)]
pub struct Radio {
    state: Mutex<State>,
    /// The air this radio is on: opened by name at construction.
    air: Arc<Air>,
}

impl Radio {
    /// The air this radio transmits to and hears from.
    #[must_use]
    pub fn air(&self) -> &Arc<Air> {
        &self.air
    }

    /// Injected packets have arrived on the air: queue them, and start
    /// receiving one if the radio is listening for it.
    pub(super) fn arrive(&self, packets: Vec<Incoming>) {
        let mut s = self.state.lock();
        let now = s.tick;
        for mut p in packets {
            p.at = now;
            if s.air.len() == AIR_QUEUE {
                s.air.pop_front();
            }
            s.air.push_back(p);
        }
        if Self::listening(&s) {
            Self::listen(&mut s);
        }
    }

    /// In `RX` with nothing coming in yet.
    fn listening(s: &State) -> bool {
        s.state == st::RX && s.flight.as_ref().is_some_and(|f| !f.tx && f.start == LISTENING)
    }

    /// In `RX` with nothing coming in: take the first packet on the air this
    /// radio can hear, and put its address `address_ticks` from now.
    fn listen(s: &mut State) {
        let cfg = s.cfg();
        let enabled = s.reg(RXADDRESSES);
        let mut found = None;
        'packets: for (i, p) in s.air.iter().enumerate() {
            if p.frequency_mhz != cfg.freq_mhz
                || p.two_mbit != cfg.two_mbit
                || u32::from(p.address_len) != cfg.address_bytes()
            {
                continue;
            }
            for n in 0..8 {
                if enabled & (1 << n) != 0 && logical_address(s, n, cfg.balen) == p.address {
                    found = Some((i, n));
                    break 'packets;
                }
            }
        }
        let Some((i, n)) = found else {
            return;
        };
        let p = s.air.remove(i).expect("found");
        let now = s.tick;
        if let Some(f) = s.flight.as_mut() {
            f.start = now;
            f.logical = n as u8;
            f.address = p.address;
            f.incoming = Some(p);
        }
        s.step = Some((now + cfg.address_ticks(), Step::Address));
    }

    fn ready_at(s: &mut State) -> u64 {
        let now = s.tick;
        let fast = s.reg(MODECNF0) & 1 != 0;
        let at = if core::mem::take(&mut s.tifs_armed) && !fast {
            s.last_end + u64::from(s.reg(TIFS)) * US
        } else if fast {
            now + RAMP_FAST
        } else {
            now + RAMP
        };
        // Strictly ahead, so the scheduler's walk reaches it.
        at.max(now + 1)
    }

    fn tx_disable_ticks(s: &State) -> u64 {
        if matches!(s.mode, 1 | 4) { 4 * US } else { 6 * US }
    }

    /// The address is out: read the packet and time the rest of it.
    fn tx_address(&self, ctx: &mut Ctx<'_>) {
        let (cfg, ptr, address) = {
            let s = self.state.lock();
            let cfg = s.cfg();
            let ptr = s.flight.as_ref().map_or(0, |f| f.ptr);
            let address = logical_address(&s, s.reg(TXADDRESS) & 7, cfg.balen);
            (cfg, ptr, address)
        };
        let hdr_len = cfg.header_ram();
        let mut head = ctx.dma_read(ptr, hdr_len);
        head.resize(hdr_len as usize, 0);
        let mut at = 0usize;
        let mut field = |bytes: u32| {
            let mut v = 0u64;
            for i in 0..bytes as usize {
                v |= u64::from(head[at + i]) << (8 * i);
            }
            at += bytes as usize;
            v
        };
        let s0 = field(cfg.s0_bytes);
        let length = field(cfg.lflen.div_ceil(8)) & ((1 << cfg.lflen) - 1);
        let s1 = field(cfg.s1_ram) & ((1 << cfg.s1len) - 1);
        let (_, sent) = cfg.payload(length as u32);
        let mut payload = if sent > 0 { ctx.dma_read(ptr + hdr_len, sent) } else { Vec::new() };
        payload.resize(sent as usize, 0);
        let mut bits = Bits::default();
        bits.put(s0, 8 * cfg.s0_bytes, cfg.big);
        bits.put(length, cfg.lflen, cfg.big);
        bits.put(s1, cfg.s1len, cfg.big);
        for b in &payload {
            bits.put(u64::from(*b), 8, cfg.big);
        }
        let crc = crc(&cfg, address, &bits.bytes, bits.len);
        let mut s = self.state.lock();
        let now = s.tick;
        let payload_at = now + u64::from(bits.len) * cfg.bit_ticks;
        if let Some(f) = s.flight.as_mut() {
            f.address = address;
            f.pdu = bits.bytes;
            f.pdu_bits = bits.len;
            f.crc = crc;
            f.crc_ok = true;
        }
        s.step = Some((payload_at.max(now + 1), Step::Payload));
        drop(s);
        ctx.fire(ADDRESS);
    }

    /// The address is in: parse the packet, write it to RAM, time the rest.
    fn rx_address(&self, ctx: &mut Ctx<'_>) {
        let (cfg, ptr, incoming, dacnf, dab, dap) = {
            let mut s = self.state.lock();
            let cfg = s.cfg();
            let dab: [u32; 8] = core::array::from_fn(|n| s.reg(DAB + 4 * n as u32));
            let dap: [u32; 8] = core::array::from_fn(|n| s.reg(DAP + 4 * n as u32));
            let dacnf = s.reg(DACNF);
            let f = s.flight.as_mut().expect("receiving");
            (cfg, f.ptr, f.incoming.take().expect("a packet"), dacnf, dab, dap)
        };
        let mut r = BitReader {
            bytes: &incoming.pdu,
            pos: 0,
            short: false,
        };
        let s0 = r.take(8 * cfg.s0_bytes, cfg.big);
        let length = r.take(cfg.lflen, cfg.big);
        let s1 = r.take(cfg.s1len, cfg.big);
        let (wanted, kept) = cfg.payload(length as u32);
        let payload: Vec<u8> = (0..kept).map(|_| r.take(8, cfg.big) as u8).collect();
        let header_bits = 8 * cfg.s0_bytes + cfg.lflen + cfg.s1len;
        let bits = header_bits + 8 * kept;
        // What the receiver clocks into its CRC, and what the sender's CRC
        // was: over everything it sent.
        let computed = crc(&cfg, incoming.address, &incoming.pdu, bits.min(8 * incoming.pdu.len() as u32));
        let sent_bits = (header_bits + 8 * wanted).min(8 * incoming.pdu.len() as u32);
        let mut received = incoming
            .crc
            .unwrap_or_else(|| crc(&cfg, incoming.address, &incoming.pdu, sent_bits));
        if incoming.corrupt {
            received ^= 1;
        }
        let crc_ok = cfg.crc_len == 0 || (received == computed && !r.short && kept == wanted);
        // RAM: S0, LENGTH, S1, payload.
        let mut ram = Vec::with_capacity((cfg.header_ram() + kept) as usize);
        ram.extend_from_slice(&s0.to_le_bytes()[..cfg.s0_bytes as usize]);
        ram.extend_from_slice(&length.to_le_bytes()[..cfg.lflen.div_ceil(8) as usize]);
        ram.extend_from_slice(&s1.to_le_bytes()[..cfg.s1_ram as usize]);
        ram.extend_from_slice(&payload);
        let _ = ctx.dma_write(ptr, &ram);
        // Device address match (§6.20.10).
        let devmatch = if dacnf & 0xff == 0 {
            DEV_OFF
        } else {
            let mut a = [0u8; 6];
            for (i, b) in payload.iter().take(6).enumerate() {
                a[i] = *b;
            }
            let base = u32::from_le_bytes([a[0], a[1], a[2], a[3]]);
            let prefix = u32::from(u16::from_le_bytes([a[4], a[5]]));
            let txadd = (s0 >> 6) & 1 == 1;
            (0..8)
                .find(|&n| {
                    dacnf & (1 << n) != 0
                        && dab[n] == base
                        && dap[n] & 0xffff == prefix
                        && (dacnf >> (8 + n)) & 1 == u32::from(txadd)
                })
                .map_or(DEV_MISS, |n| n as u8)
        };
        let mut s = self.state.lock();
        let now = s.tick;
        let payload_at = now + u64::from(bits) * cfg.bit_ticks;
        s.rssi = incoming.rssi;
        s.rxmatch = u32::from(s.flight.as_ref().map_or(0, |f| f.logical));
        if let Some(f) = s.flight.as_mut() {
            f.pdu = incoming.pdu.clone();
            f.pdu_bits = bits;
            f.crc = received;
            f.crc_ok = crc_ok;
            f.rssi = incoming.rssi;
            f.devmatch = devmatch;
            f.pdustat = wanted > kept;
        }
        s.step = Some((payload_at.max(now + 1), Step::Payload));
        drop(s);
        ctx.fire(ADDRESS);
    }

    fn end(&self, ctx: &mut Ctx<'_>) {
        // END_DISABLE with DISABLED_TXEN or DISABLED_RXEN (§6.20.9), read
        // before the state lock: the common registers' lock ranks beside it.
        let shorts = ctx.shorts();
        let (sent, heard) = {
            let mut s = self.state.lock();
            let now = s.tick;
            let Some(f) = s.flight.take() else {
                return;
            };
            let cfg = s.cfg();
            // ... at the default ramp-up.
            let shorts_turn =
                shorts & 0b10 != 0 && shorts & 0b1100 != 0 && s.reg(MODECNF0) & 1 == 0;
            s.last_end = now;
            s.tifs_armed = shorts_turn;
            if f.tx {
                s.state = st::TXIDLE;
                let p1 = s.reg(PCNF1);
                (
                    Some(Transmission {
                        start_tick: f.start,
                        end_tick: now,
                        frequency_mhz: cfg.freq_mhz,
                        mode: s.mode as u8,
                        address: f.address,
                        address_len: cfg.address_bytes() as u8,
                        pdu: f.pdu,
                        pdu_bits: f.pdu_bits,
                        crc: f.crc,
                        crc_len: cfg.crc_len as u8,
                        whitening: (p1 >> 25 & 1 != 0).then_some((s.reg(DATAWHITEIV) | 0x40) as u8),
                        tx_power: s.reg(TXPOWER) as u8 as i8,
                    }),
                    None,
                )
            } else {
                s.state = st::RXIDLE;
                s.crcstatus = u32::from(f.crc_ok);
                s.rxcrc = f.crc;
                (
                    None,
                    Some(Reception {
                        start_tick: f.start,
                        end_tick: now,
                        frequency_mhz: cfg.freq_mhz,
                        address: f.address,
                        logical: f.logical,
                        crc_ok: f.crc_ok,
                    }),
                )
            }
        };
        if let Some(t) = sent {
            self.air.transmitted(t);
        }
        if let Some(h) = heard {
            ctx.fire(if h.crc_ok { CRCOK } else { CRCERROR });
            self.air.received(h);
        }
        ctx.fire(END);
    }
}

impl Peripheral for Radio {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn attached(&self, shared: &Arc<Shared<Self>>) {
        self.air.bind(Arc::downgrade(shared));
    }

    fn task(&self, ctx: &mut Ctx<'_>, offset: u32) {
        let mut s = self.state.lock();
        let now = s.tick;
        match offset {
            TXEN | RXEN if s.state == st::DISABLED => {
                s.mode = s.reg(MODE);
                s.state = if offset == TXEN { st::TXRU } else { st::RXRU };
                let at = Self::ready_at(&mut s);
                s.step = Some((at, Step::Ready));
            }
            START if s.state == st::TXIDLE => {
                let cfg = s.cfg();
                s.state = st::TX;
                s.flight = Some(Flight {
                    tx: true,
                    start: now,
                    ptr: s.reg(PACKETPTR),
                    ..Flight::default()
                });
                s.step = Some((now + cfg.address_ticks(), Step::Address));
            }
            START if s.state == st::RXIDLE => {
                s.state = st::RX;
                s.flight = Some(Flight {
                    tx: false,
                    start: LISTENING,
                    ptr: s.reg(PACKETPTR),
                    ..Flight::default()
                });
                Self::listen(&mut s);
            }
            STOP => match s.state {
                st::TX => {
                    s.state = st::TXIDLE;
                    s.flight = None;
                    s.step = None;
                }
                st::RX => {
                    s.state = st::RXIDLE;
                    s.flight = None;
                    s.step = None;
                }
                _ => {}
            },
            DISABLE => match s.state {
                st::TXRU | st::TXIDLE | st::TX => {
                    s.state = st::TXDISABLE;
                    s.flight = None;
                    let at = now + Self::tx_disable_ticks(&s);
                    s.step = Some((at, Step::Disabled));
                }
                st::TXDISABLE => {}
                _ => {
                    // From the receive side tRXDIS is 0, and from DISABLED
                    // there is nothing to wait for.
                    s.state = st::DISABLED;
                    s.flight = None;
                    s.step = None;
                    drop(s);
                    ctx.fire(DISABLED);
                }
            },
            RSSISTART => {
                s.rssisample = u32::from(s.rssi & 0x7f);
                drop(s);
                ctx.fire(RSSIEND);
            }
            RSSISTOP | BCSTART | BCSTOP => {}
            _ => {}
        }
    }

    fn read(&self, offset: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        match offset {
            CRCSTATUS => s.crcstatus,
            RXMATCH => s.rxmatch,
            RXCRC => s.rxcrc,
            DAI => s.dai,
            PDUSTAT => s.pdustat,
            STATE => u32::from(s.state),
            RSSISAMPLE => s.rssisample,
            DATAWHITEIV => s.reg(DATAWHITEIV) | 0x40,
            _ => s.reg(offset),
        }
    }

    fn write(&self, _ctx: &mut Ctx<'_>, offset: u32, value: u32) {
        let mut s = self.state.lock();
        if offset == POWER && value & 1 == 0 {
            // Powering the block off puts it back to its reset state.
            let tick = s.tick;
            let air = core::mem::take(&mut s.air);
            *s = State::new();
            s.tick = tick;
            s.air = air;
            s.regs[config_index(POWER).expect("POWER")] = 0;
            return;
        }
        if let Some(i) = config_index(offset) {
            s.regs[i] = value & CONFIG[i].1;
        }
    }

    fn short(&self, bit: u32) -> Option<(u32, u32)> {
        Some(match bit {
            0 => (READY, START),
            1 => (END, DISABLE),
            2 => (DISABLED, TXEN),
            3 => (DISABLED, RXEN),
            4 => (ADDRESS, RSSISTART),
            5 => (END, START),
            6 => (ADDRESS, BCSTART),
            8 => (DISABLED, RSSISTOP),
            18 => (TXREADY, START),
            19 => (RXREADY, START),
            _ => return None,
        })
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let tick = s.tick;
        *s = State::new();
        s.tick = tick;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.state.lock().clone();
        for v in s.regs {
            w.write_u32(v)?;
        }
        w.write_u8(s.state)?;
        w.write_u64(s.tick)?;
        match s.step {
            None => w.write_u8(0xff)?,
            Some((at, step)) => {
                w.write_u8(step.code())?;
                w.write_u64(at)?;
            }
        }
        w.write_u32(s.mode)?;
        for v in [s.crcstatus, s.rxmatch, s.rxcrc, s.dai, s.pdustat, s.rssisample] {
            w.write_u32(v)?;
        }
        w.write_u8(s.rssi)?;
        w.write_u64(s.last_end)?;
        w.write_bool(s.tifs_armed)?;
        match &s.flight {
            None => w.write_bool(false)?,
            Some(f) => {
                w.write_bool(true)?;
                w.write_bool(f.tx)?;
                w.write_u64(f.start)?;
                w.write_u32(f.ptr)?;
                match &f.incoming {
                    None => w.write_bool(false)?,
                    Some(p) => {
                        w.write_bool(true)?;
                        p.save(w)?;
                    }
                }
                w.write_bytes(&f.pdu)?;
                w.write_u32(f.pdu_bits)?;
                w.write_u32(f.crc)?;
                w.write_bool(f.crc_ok)?;
                w.write_u64(f.address)?;
                w.write_u8(f.logical)?;
                w.write_u8(f.rssi)?;
                w.write_u8(f.devmatch)?;
                w.write_bool(f.pdustat)?;
            }
        }
        w.write_seq_len(s.air.len() as u64)?;
        for p in &s.air {
            p.save(w)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let bad = |what: &str| Error::State(alloc::format!("nrf.radio: {what}"));
        let mut s = State::new();
        for (i, slot) in s.regs.iter_mut().enumerate() {
            *slot = r.read_u32()? & CONFIG[i].1;
        }
        s.state = r.read_u8()?;
        if !matches!(s.state, 0..=4 | 9..=12) {
            return Err(bad("STATE out of range"));
        }
        s.tick = r.read_u64()?;
        let code = r.read_u8()?;
        if code != 0xff {
            let step = Step::from_code(code).ok_or_else(|| bad("unknown step"))?;
            s.step = Some((r.read_u64()?, step));
        }
        s.mode = r.read_u32()? & 0xf;
        s.crcstatus = r.read_u32()? & 1;
        s.rxmatch = r.read_u32()? & 7;
        s.rxcrc = r.read_u32()? & 0x00ff_ffff;
        s.dai = r.read_u32()? & 7;
        s.pdustat = r.read_u32()? & 7;
        s.rssisample = r.read_u32()? & 0x7f;
        s.rssi = r.read_u8()?;
        s.last_end = r.read_u64()?;
        s.tifs_armed = r.read_bool()?;
        if r.read_bool()? {
            let tx = r.read_bool()?;
            let start = r.read_u64()?;
            let ptr = r.read_u32()?;
            let incoming = if r.read_bool()? { Some(Incoming::load(r)?) } else { None };
            let pdu = r.read_bytes()?.to_vec();
            let pdu_bits = r.read_u32()?;
            if u64::from(pdu_bits) > 8 * pdu.len() as u64 {
                return Err(bad("PDU shorter than its bit count"));
            }
            s.flight = Some(Flight {
                tx,
                start,
                ptr,
                incoming,
                pdu,
                pdu_bits,
                crc: r.read_u32()?,
                crc_ok: r.read_bool()?,
                address: r.read_u64()?,
                logical: r.read_u8()? & 7,
                rssi: r.read_u8()?,
                devmatch: r.read_u8()?,
                pdustat: r.read_bool()?,
            });
        }
        let n = r.read_seq_len(air::INCOMING_MIN_BYTES)?;
        if n > AIR_QUEUE as u64 {
            return Err(bad("more packets on the air than it holds"));
        }
        for _ in 0..n {
            s.air.push_back(Incoming::load(r)?);
        }
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        self.state.lock().step.map(|(at, _)| at)
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let step = {
            let mut s = self.state.lock();
            if to <= s.tick {
                return;
            }
            match s.step {
                Some((at, step)) if at <= to => {
                    s.tick = at;
                    s.step = None;
                    step
                }
                _ => {
                    s.tick = to;
                    return;
                }
            }
        };
        match step {
            Step::Ready => {
                let tx = {
                    let mut s = self.state.lock();
                    let tx = s.state == st::TXRU;
                    s.state = if tx { st::TXIDLE } else { st::RXIDLE };
                    tx
                };
                ctx.fire(READY);
                ctx.fire(if tx { TXREADY } else { RXREADY });
            }
            Step::Address => {
                let tx = self.state.lock().flight.as_ref().is_some_and(|f| f.tx);
                if tx {
                    self.tx_address(ctx);
                } else {
                    self.rx_address(ctx);
                }
            }
            Step::Payload => {
                let devmatch = {
                    let mut s = self.state.lock();
                    let now = s.tick;
                    let cfg = s.cfg();
                    let crc_ticks = u64::from(8 * cfg.crc_len) * cfg.bit_ticks;
                    s.step = Some(((now + crc_ticks).max(now + 1), Step::End));
                    let (devmatch, pdustat) = s
                        .flight
                        .as_ref()
                        .map_or((DEV_OFF, false), |f| (if f.tx { DEV_OFF } else { f.devmatch }, f.pdustat));
                    if s.flight.as_ref().is_some_and(|f| !f.tx) {
                        s.pdustat = u32::from(pdustat);
                    }
                    if devmatch < 8 {
                        s.dai = u32::from(devmatch);
                    }
                    devmatch
                };
                ctx.fire(PAYLOAD);
                match devmatch {
                    DEV_OFF => {}
                    DEV_MISS => ctx.fire(DEVMISS),
                    _ => ctx.fire(DEVMATCH),
                }
            }
            Step::End => self.end(ctx),
            Step::Disabled => {
                self.state.lock().state = st::DISABLED;
                ctx.fire(DISABLED);
            }
        }
    }
}

/// The `nrf.radio` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "nRF52 RADIO at packet level: tasks, shortcuts, timing and EasyDMA, on a named air the embedder transmits and receives on",
    properties: &[
        COMMON_PROPERTIES[0],
        COMMON_PROPERTIES[1],
        PropertySpec {
            name: "air",
            kind: ValueKind::Str,
            required: false,
            summary: "the air door's name: the embedder's end of the radio, and a record/replay channel (default \"radio\")",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Radio>> {
    periph::build(props, |r, props| {
        let name = r.optional_str("air")?.unwrap_or(air::DEFAULT_AIR);
        let air = air::attach(props, name)?;
        Ok(Radio {
            state: Mutex::with_rank(LockRank::DEVICE, State::new()),
            air,
        })
    })
}

glue!(build, periph::schema(CLASS_NAME).prop(PropSchema::new("air", ValueKind::Str)));

#[cfg(test)]
mod tests;
