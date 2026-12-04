//! The IFX I2C stack between the register file and the application: the data
//! link layer (IFX I2C Protocol §3), the network and transport layers (§4,
//! §5) and the presentation layer that carries the Shielded Connection (§6).
//!
//! Everything here is a pure state machine over byte strings. The register
//! file in the parent module hands [`Link::receive`] whatever the master wrote
//! to `DATA` and reads back [`Link::out`]; nothing in this file knows about the
//! bus, the clock or the application above it.

use alloc::vec;
use alloc::vec::Vec;

use purecrypto::cipher::{Aes128, Ccm};
use purecrypto::hash::{Digest, Hmac, Sha256};

use crate::core::entropy::EntropyMeter;
use crate::core::error::Result;
use crate::core::rand::Stream;
use crate::core::state::{Sink, Source};

/// `FCTR.FTYPE`: a control frame (§3.2, Table 3-1).
const FTYPE_CONTROL: u8 = 0x80;
/// `FCTR.SEQCTR` = ACK.
const SEQCTR_ACK: u8 = 0;
/// `FCTR.SEQCTR` = NAK.
const SEQCTR_NAK: u8 = 1;
/// `FCTR.SEQCTR` = reset the frame counters.
const SEQCTR_RESYNC: u8 = 2;
/// `FCTR` bit 4, RFU.
const FCTR_RFU: u8 = 0x10;

/// `FCTR` ‖ `LEN` ‖ `FCS`: the bytes a frame adds around its packet.
pub(super) const FRAME_OVERHEAD: usize = 5;

/// `DATA_REG_LEN` out of reset, and the most the part accepts (SRM Table 13:
/// `MAX_PACKET_SIZE` = 0x110, and `MAX_PACKET_SIZE` = `DATA_REG_LEN` − 5).
pub const DATA_REG_LEN_MAX: u16 = 0x115;
/// The least `DATA_REG_LEN` the protocol allows (§2.1, Table 2-1).
pub(super) const DATA_REG_LEN_MIN: u16 = 0x10;

/// `PCTR.PRESENCE` (§6.1, Table 6-1).
pub const PCTR_PRESENCE: u8 = 0x08;
/// `PCTR.CHAIN` (§5.1, Table 5-1).
const CHAIN_MASK: u8 = 0x07;
const CHAIN_NONE: u8 = 0x00;
const CHAIN_FIRST: u8 = 0x01;
const CHAIN_MIDDLE: u8 = 0x02;
const CHAIN_LAST: u8 = 0x04;
const CHAIN_ERROR: u8 = 0x07;

/// The longest APDU reassembled from a chain. The part's own limit is the
/// Maximum Com Buffer Size (`0xE0C6`, 0x615 bytes) plus the presentation
/// layer's header and MAC; anything longer is a broken chain, and the
/// application answers "insufficient memory" for what gets through.
const MAX_REASSEMBLY: usize = 0x800;

/// The frame checksum (§3.3): CRC-16 with the CCITT polynomial
/// x¹⁶ + x¹² + x⁵ + 1, processed least significant bit first (the reflected
/// constant `0x8408`) from a seed of zero — the bit loop of §8.1.1.
#[must_use]
pub fn fcs(data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &byte in data {
        let mut c = byte;
        for _ in 0..8 {
            if (crc ^ u16::from(c)) & 1 != 0 {
                crc = (crc >> 1) ^ 0x8408;
            } else {
                crc >>= 1;
            }
            c >>= 1;
        }
    }
    crc
}

/// One frame: `FCTR` ‖ `LEN` ‖ packet ‖ `FCS` (§3.1, Figure 3-1).
///
/// `FCS` goes on the wire most significant byte first. §3.3 says "low byte ‖
/// high byte", but Infineon's own host library (`optiga-trust-m`,
/// `ifx_i2c_data_link_layer.c`, MIT) — the code every real part has been
/// talking to — writes and checks the high byte first, and a model has to
/// agree with the master it will meet, not with the sentence.
#[must_use]
pub fn frame(fctr: u8, packet: &[u8]) -> Vec<u8> {
    let len = packet.len() as u16;
    let mut out = Vec::with_capacity(packet.len() + FRAME_OVERHEAD);
    out.push(fctr);
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(packet);
    let crc = fcs(&out);
    out.extend_from_slice(&crc.to_be_bytes());
    out
}

/// A complete inbound APDU (or presentation-layer message), as the transport
/// layer reassembled it.
#[derive(Debug)]
pub(super) struct Inbound {
    pub payload: Vec<u8>,
    /// Whether the first packet carried `PCTR.PRESENCE` (§6.1).
    pub presence: bool,
}

/// The data link and transport layers, slave side, with `WIN_SIZE` = 1 (SRM
/// Table 13).
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Link {
    /// `DATA_REG_LEN`, as negotiated (§2.1).
    pub data_reg_len: u16,
    /// The number of the last data frame this side sent (`FRNR`).
    tx_seq: u8,
    /// The number of the last data frame received correctly.
    rx_seq: u8,
    /// The frame waiting in `DATA` for the master to read; empty for none.
    pub out: Vec<u8>,
    /// The packet of the last data frame sent, until it is acknowledged.
    /// Empty for none — a packet always has its `PCTR`.
    unacked: Vec<u8>,
    /// The packets of a chained response still to go after `unacked`.
    pending: Vec<Vec<u8>>,
    /// The whole of the last response, for a master that reports a chaining
    /// error and wants it again (§5.2).
    chain: Vec<Vec<u8>>,
    /// An inbound chain being reassembled.
    rx_apdu: Vec<u8>,
    rx_chaining: bool,
    rx_presence: bool,
}

impl Link {
    pub(super) fn new() -> Link {
        Link {
            data_reg_len: DATA_REG_LEN_MAX,
            // §3.5.1: "The tokens in the places S3 and A0 mark the reset
            // state" — the first frame either side sends is number 0.
            tx_seq: 3,
            rx_seq: 3,
            out: Vec::new(),
            unacked: Vec::new(),
            pending: Vec::new(),
            chain: Vec::new(),
            rx_apdu: Vec::new(),
            rx_chaining: false,
            rx_presence: false,
        }
    }

    /// `MAX_PACKET_SIZE`, `PCTR` included.
    pub(super) fn max_packet(&self) -> usize {
        usize::from(self.data_reg_len) - FRAME_OVERHEAD
    }

    /// A frame the master wrote to `DATA`. Answers an APDU once one is
    /// complete; every other outcome leaves its reply in [`Link::out`].
    ///
    /// `overflow` is the physical layer saying the write ran past
    /// `DATA_REG_LEN` (Table 3-2, "Layer 1 receive buffer overflow").
    pub(super) fn receive(&mut self, f: &[u8], overflow: bool) -> Option<Inbound> {
        // Whatever was in DATA is superseded by whatever this provokes.
        self.out.clear();
        if overflow || f.len() < FRAME_OVERHEAD {
            self.nak();
            return None;
        }
        let fctr = f[0];
        let len = usize::from(u16::from_be_bytes([f[1], f[2]]));
        let control = fctr & FTYPE_CONTROL != 0;
        if f.len() != FRAME_OVERHEAD + len {
            // Table 3-2: a control frame of the wrong size is dropped, a data
            // frame of the wrong size is a framing error.
            if !control {
                self.nak();
            }
            return None;
        }
        let crc = fcs(&f[..3 + len]);
        if f[3 + len..] != crc.to_be_bytes() {
            self.nak();
            return None;
        }
        let seqctr = (fctr >> 5) & 3;
        let frnr = (fctr >> 2) & 3;
        let acknr = fctr & 3;
        if fctr & FCTR_RFU != 0 {
            self.nak();
            return None;
        }

        if control {
            if len != 0 {
                return None;
            }
            match seqctr {
                SEQCTR_ACK => {
                    if !self.unacked.is_empty() && acknr == self.tx_seq {
                        self.unacked.clear();
                        self.send_next();
                    }
                }
                SEQCTR_NAK => {
                    if !self.unacked.is_empty() && acknr == self.tx_seq {
                        self.resend();
                    }
                }
                SEQCTR_RESYNC => self.resync(),
                _ => self.nak(),
            }
            return None;
        }

        // A data frame.
        if seqctr == SEQCTR_RESYNC || seqctr == 3 || len == 0 || len > self.max_packet() {
            self.nak();
            return None;
        }
        if frnr == (self.rx_seq + 1) & 3 {
            self.rx_seq = frnr;
            // With a window of one the master cannot have sent this without
            // having taken everything this side said: a new frame retires the
            // previous response however its acknowledge was carried.
            self.unacked.clear();
            self.pending.clear();
            return self.transport(&f[3..3 + len]);
        }
        // Table 3-2, "data frame number not expected": acknowledge the last
        // good one. If that frame was answered by a data frame the master
        // evidently never saw, the answer *is* the acknowledge, so it goes
        // again rather than a bare ACK the master would wait behind forever.
        if self.unacked.is_empty() {
            self.ack();
        } else {
            self.resend();
        }
        None
    }

    /// The transport layer: chaining (§5).
    fn transport(&mut self, p: &[u8]) -> Option<Inbound> {
        let pctr = p[0];
        let presence = pctr & PCTR_PRESENCE != 0;
        let data = &p[1..];
        // MAX_NET_CHAN is 1 (SRM Table 13): CHAN must be zero.
        if pctr & 0xf0 != 0 {
            self.chain_error();
            return None;
        }
        match pctr & CHAIN_MASK {
            CHAIN_NONE => {
                if self.rx_chaining {
                    self.chain_error();
                    return None;
                }
                Some(Inbound {
                    payload: data.to_vec(),
                    presence,
                })
            }
            CHAIN_FIRST => {
                if self.rx_chaining || p.len() != self.max_packet() {
                    self.chain_error();
                    return None;
                }
                self.rx_chaining = true;
                self.rx_presence = presence;
                self.rx_apdu = data.to_vec();
                self.ack();
                None
            }
            CHAIN_MIDDLE => {
                if !self.rx_chaining
                    || p.len() != self.max_packet()
                    || self.rx_apdu.len() + data.len() > MAX_REASSEMBLY
                {
                    self.chain_error();
                    return None;
                }
                self.rx_apdu.extend_from_slice(data);
                self.ack();
                None
            }
            CHAIN_LAST => {
                if !self.rx_chaining || self.rx_apdu.len() + data.len() > MAX_REASSEMBLY {
                    self.chain_error();
                    return None;
                }
                self.rx_apdu.extend_from_slice(data);
                self.rx_chaining = false;
                Some(Inbound {
                    payload: core::mem::take(&mut self.rx_apdu),
                    presence: self.rx_presence,
                })
            }
            CHAIN_ERROR => {
                // The master could not reassemble what this side sent: send
                // the whole response again from its first packet (§5.2, "the
                // transmitter can repeat the chain").
                if self.chain.is_empty() {
                    self.ack();
                } else {
                    let mut packets = self.chain.clone();
                    let first = packets.remove(0);
                    self.pending = packets;
                    self.send_data(first);
                }
                None
            }
            _ => {
                self.chain_error();
                None
            }
        }
    }

    /// §5.2: a broken inbound chain is answered with a packet that is nothing
    /// but a `PCTR` whose `CHAIN` is `111`.
    fn chain_error(&mut self) {
        self.rx_chaining = false;
        self.rx_apdu.clear();
        self.chain.clear();
        self.pending.clear();
        self.send_data(vec![CHAIN_ERROR]);
    }

    /// Send a response, split into as many packets as `DATA_REG_LEN` needs.
    pub(super) fn respond(&mut self, payload: &[u8], presence: bool) {
        let room = self.max_packet() - 1;
        let p = if presence { PCTR_PRESENCE } else { 0 };
        let mut packets = Vec::new();
        if payload.len() <= room {
            let mut packet = Vec::with_capacity(payload.len() + 1);
            packet.push(p | CHAIN_NONE);
            packet.extend_from_slice(payload);
            packets.push(packet);
        } else {
            let pieces: Vec<&[u8]> = payload.chunks(room).collect();
            let last = pieces.len() - 1;
            for (i, piece) in pieces.into_iter().enumerate() {
                let chain = match i {
                    0 => CHAIN_FIRST,
                    i if i == last => CHAIN_LAST,
                    _ => CHAIN_MIDDLE,
                };
                let mut packet = Vec::with_capacity(piece.len() + 1);
                packet.push(p | chain);
                packet.extend_from_slice(piece);
                packets.push(packet);
            }
        }
        self.chain = packets.clone();
        let first = packets.remove(0);
        self.pending = packets;
        self.send_data(first);
    }

    /// A new data frame, which also acknowledges the last one received.
    fn send_data(&mut self, packet: Vec<u8>) {
        self.tx_seq = (self.tx_seq + 1) & 3;
        self.out = frame((self.tx_seq << 2) | self.rx_seq, &packet);
        self.unacked = packet;
    }

    /// The unacknowledged frame again, under its own number (§3.4.2).
    fn resend(&mut self) {
        self.out = frame((self.tx_seq << 2) | self.rx_seq, &self.unacked);
    }

    fn send_next(&mut self) {
        if !self.pending.is_empty() {
            let packet = self.pending.remove(0);
            self.send_data(packet);
        }
    }

    /// A control frame acknowledging the last good data frame.
    fn ack(&mut self) {
        self.out = frame(FTYPE_CONTROL | (SEQCTR_ACK << 5) | self.rx_seq, &[]);
    }

    /// Table 3-2: "Send NAK: frame number is last correct frame received + 1".
    fn nak(&mut self) {
        self.out = frame(
            FTYPE_CONTROL | (SEQCTR_NAK << 5) | ((self.rx_seq + 1) & 3),
            &[],
        );
    }

    /// The reset-frame-counters control frame (§3.2, `FCTR` = 0xC0).
    fn resync(&mut self) {
        let data_reg_len = self.data_reg_len;
        *self = Link::new();
        self.data_reg_len = data_reg_len;
    }

    pub(super) fn save<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        w.write_u16(self.data_reg_len)?;
        w.write_u8(self.tx_seq)?;
        w.write_u8(self.rx_seq)?;
        w.write_bytes(&self.out)?;
        w.write_bytes(&self.unacked)?;
        write_list(w, &self.pending)?;
        write_list(w, &self.chain)?;
        w.write_bytes(&self.rx_apdu)?;
        w.write_bool(self.rx_chaining)?;
        w.write_bool(self.rx_presence)
    }

    pub(super) fn load<'a, R: Source<'a> + ?Sized>(r: &mut R) -> Result<Link> {
        let data_reg_len = r.read_u16()?.clamp(DATA_REG_LEN_MIN, DATA_REG_LEN_MAX);
        Ok(Link {
            data_reg_len,
            tx_seq: r.read_u8()? & 3,
            rx_seq: r.read_u8()? & 3,
            out: r.read_bytes()?.to_vec(),
            unacked: r.read_bytes()?.to_vec(),
            pending: read_list(r)?,
            chain: read_list(r)?,
            rx_apdu: r.read_bytes()?.to_vec(),
            rx_chaining: r.read_bool()?,
            rx_presence: r.read_bool()?,
        })
    }
}

pub(super) fn write_list<S: Sink + ?Sized>(w: &mut S, list: &[Vec<u8>]) -> Result<()> {
    w.write_seq_len(list.len() as u64)?;
    for item in list {
        w.write_bytes(item)?;
    }
    Ok(())
}

pub(super) fn read_list<'a, R: Source<'a> + ?Sized>(r: &mut R) -> Result<Vec<Vec<u8>>> {
    let n = r.read_seq_len(8)?;
    let mut out = Vec::new();
    for _ in 0..n {
        out.push(r.read_bytes()?.to_vec());
    }
    Ok(out)
}

// ---------------------------------------------------------------------------
// The presentation layer (§6): the Shielded Connection
// ---------------------------------------------------------------------------

/// `SCTR` values (§6.2, Table 6-2).
pub(super) const SCTR_HELLO: u8 = 0x00;
pub(super) const SCTR_FINISHED: u8 = 0x08;
pub(super) const SCTR_RECORD: u8 = 0x20;
pub(super) const SCTR_ALERT_FATAL: u8 = 0x40;
pub(super) const SCTR_ALERT_INTEGRITY: u8 = 0x44;
pub(super) const SCTR_SAVE_CONTEXT: u8 = 0x60;
pub(super) const SCTR_CONTEXT_SAVED: u8 = 0x64;
pub(super) const SCTR_RESTORE_CONTEXT: u8 = 0x68;
pub(super) const SCTR_CONTEXT_RESTORED: u8 = 0x6c;
/// `SCTR.PROTECTION`: the master's payload is protected.
pub(super) const PROTECT_MASTER: u8 = 0x01;
/// `SCTR.PROTECTION`: the slave's payload is protected.
pub(super) const PROTECT_SLAVE: u8 = 0x02;

/// `PVER` bit 0: pre-shared secret, TLS PRF SHA256, AES128-CCM8 (Table 6-3).
pub(super) const PVER_PRE_SHARED: u8 = 0x01;

/// The label of the session key derivation (§6.3.5, step 3).
const LABEL: &[u8] = b"Platform Binding";
/// TRANS_REPEAT (SRM Table 13), the sequence-number acceptance window (§6.4.1).
const TRANS_REPEAT: u64 = 3;
/// The CCM tag length of AES128-CCM8.
const MAC: usize = 8;
/// RND ‖ xSEQ, the payload of a Finished message.
const FINISHED_PLAIN: usize = 32 + 4;

/// `P_hash` of RFC 5246 §5: `HMAC(secret, A(1) ‖ seed) ‖ HMAC(secret, A(2) ‖
/// seed) ‖ …`, with `A(0) = seed`.
pub fn p_hash<D: Digest>(secret: &[u8], seed: &[u8], out: &mut [u8]) {
    let mut a = Hmac::<D>::mac(secret, seed);
    let mut filled = 0;
    while filled < out.len() {
        let mut h = Hmac::<D>::new(secret);
        h.update(a.as_ref());
        h.update(seed);
        let block = h.finalize();
        let take = (out.len() - filled).min(block.as_ref().len());
        out[filled..filled + take].copy_from_slice(&block.as_ref()[..take]);
        filled += take;
        a = Hmac::<D>::mac(secret, a.as_ref());
    }
}

/// The session keys: MasterEncKey ‖ SlaveEncKey ‖ MasterEncNonce ‖
/// SlaveEncNonce, forty bytes of `PRF("Platform Binding", RND ‖ secret)`
/// (§6.3.2, Figure 6-1).
///
/// The figure leaves which input is the PRF's secret and which its seed to the
/// reader; Infineon's host library (`ifx_i2c_presentation_layer.c`, MIT) keys
/// the PRF with the pre-shared secret and seeds it with the label and RND, and
/// that is what this has to interoperate with.
fn session_keys(secret: &[u8], rnd: &[u8; 32]) -> [u8; 40] {
    let mut seed = Vec::with_capacity(LABEL.len() + 32);
    seed.extend_from_slice(LABEL);
    seed.extend_from_slice(rnd);
    let mut keys = [0u8; 40];
    p_hash::<Sha256>(secret, &seed, &mut keys);
    keys
}

/// Offsets into the forty bytes of [`session_keys`] (§6.3.2): the master
/// encrypts with the first key and nonce, the slave with the second.
const MASTER_KEY: usize = 0;
const SLAVE_KEY: usize = 16;
const MASTER_NONCE: usize = 32;
const SLAVE_NONCE: usize = 36;

/// `SCTR ‖ xSEQ ‖ PVER ‖ length`, the associated data of every CCM operation
/// (§6.3.3 – §6.3.4).
fn aad(sctr: u8, seq: u32, len: usize) -> [u8; 8] {
    let s = seq.to_be_bytes();
    let l = (len as u16).to_be_bytes();
    [sctr, s[0], s[1], s[2], s[3], PVER_PRE_SHARED, l[0], l[1]]
}

fn ccm(keys: &[u8; 40], key_at: usize, nonce_at: usize) -> (Ccm<Aes128, MAC>, [u8; 4]) {
    let mut key = [0u8; 16];
    key.copy_from_slice(&keys[key_at..key_at + 16]);
    let mut nonce = [0u8; 4];
    nonce.copy_from_slice(&keys[nonce_at..nonce_at + 4]);
    (Ccm::new(Aes128::new(&key)), nonce)
}

/// Encrypt and MAC `plain` the way one side of the link does (Figures 6-2 to
/// 6-5): AES128-CCM8 with nonce `EncNonce ‖ seq`.
pub fn seal(keys: &[u8; 40], slave: bool, sctr: u8, seq: u32, plain: &[u8]) -> Vec<u8> {
    let (key_at, nonce_at) = if slave {
        (SLAVE_KEY, SLAVE_NONCE)
    } else {
        (MASTER_KEY, MASTER_NONCE)
    };
    let (cipher, prefix) = ccm(keys, key_at, nonce_at);
    let mut nonce = [0u8; 8];
    nonce[..4].copy_from_slice(&prefix);
    nonce[4..].copy_from_slice(&seq.to_be_bytes());
    let mut out = plain.to_vec();
    let tag = cipher.encrypt(&nonce, &aad(sctr, seq, plain.len()), &mut out);
    out.extend_from_slice(&tag);
    out
}

/// The inverse of [`seal`]: `None` when the MAC does not check out.
pub fn open(keys: &[u8; 40], slave: bool, sctr: u8, seq: u32, sealed: &[u8]) -> Option<Vec<u8>> {
    if sealed.len() < MAC {
        return None;
    }
    let (key_at, nonce_at) = if slave {
        (SLAVE_KEY, SLAVE_NONCE)
    } else {
        (MASTER_KEY, MASTER_NONCE)
    };
    let (cipher, prefix) = ccm(keys, key_at, nonce_at);
    let mut nonce = [0u8; 8];
    nonce[..4].copy_from_slice(&prefix);
    nonce[4..].copy_from_slice(&seq.to_be_bytes());
    let split = sealed.len() - MAC;
    let mut out = sealed[..split].to_vec();
    let aad = aad(sctr, seq, split);
    cipher
        .try_decrypt(&nonce, &aad, &mut out, &fixed::<MAC>(&sealed[split..]))
        .ok()?;
    Some(out)
}

/// An established Shielded Connection.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct Session {
    pub keys: [u8; 40],
    /// The last master sequence number accepted (MSEQ, §6.4.1).
    pub mseq: u32,
    /// The last slave sequence number used (SSEQ).
    pub sseq: u32,
}

/// A handshake between Hello and Finished.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Hello {
    rnd: [u8; 32],
    sseq: u32,
    keys: [u8; 40],
}

/// What the presentation layer made of a message.
#[derive(Debug)]
pub(super) enum Unwrapped {
    /// Answered here; the application never sees it.
    Reply(Vec<u8>),
    /// An APDU for the application, and whether it arrived protected.
    Apdu {
        sctr: u8,
        apdu: Vec<u8>,
        protected: bool,
    },
}

/// The presentation layer, slave side.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub(super) struct Prl {
    hello: Option<Hello>,
    pub session: Option<Session>,
    /// The context Manage Context saved (§6.5).
    saved: Option<Session>,
    /// The last record response, for a master that reports it could not
    /// verify it (§6.2, footnote 2: "retransmit … upon retransmitting the
    /// regarded sequence number gets increased").
    last: Option<(u8, Vec<u8>)>,
}

impl Prl {
    /// Forget the live connection, as a reset does. A saved context survives:
    /// keeping a session across a power cycle is what saving it is for.
    pub(super) fn reset(&mut self) {
        self.hello = None;
        self.session = None;
        self.last = None;
    }

    /// Take apart one message. `secret` is the Platform Binding Secret the
    /// handshake keys itself from (`0xE140`).
    pub(super) fn unwrap(
        &mut self,
        payload: &[u8],
        secret: &[u8],
        stream: &mut Stream,
        meter: &EntropyMeter,
    ) -> Unwrapped {
        let fatal = || Unwrapped::Reply(vec![SCTR_ALERT_FATAL]);
        let Some(&sctr) = payload.first() else {
            return fatal();
        };
        match sctr {
            SCTR_HELLO => {
                // §6.3.5 step 1: "The protocol state gets cleared and
                // re-started in case the protocol was already started", and
                // §6.5: a Hello flushes a saved context.
                self.reset();
                self.saved = None;
                if payload.len() != 2 || payload[1] & PVER_PRE_SHARED == 0 || secret.is_empty() {
                    return fatal();
                }
                let mut rnd = [0u8; 32];
                stream.fill(&mut rnd);
                // Figure 6-6: SSEQ is drawn from 0 to 0xFFFF.
                let sseq = u32::from(stream.next_u32() as u16);
                let keys = session_keys(secret, &rnd);
                self.hello = Some(Hello { rnd, sseq, keys });
                let mut out = vec![SCTR_HELLO, PVER_PRE_SHARED];
                out.extend_from_slice(&rnd);
                out.extend_from_slice(&sseq.to_be_bytes());
                // RND and SSEQ go out in the clear.
                meter.deliver(32 + 2);
                Unwrapped::Reply(out)
            }
            SCTR_FINISHED => {
                let Some(hello) = self.hello.take() else {
                    return fatal();
                };
                if payload.len() != 1 + 4 + FINISHED_PLAIN + MAC {
                    return fatal();
                }
                let sseq = u32::from_be_bytes([payload[1], payload[2], payload[3], payload[4]]);
                if sseq != hello.sseq {
                    return fatal();
                }
                // §6.3.5 step 5: decrypt and check it is RND ‖ SSEQ.
                let Some(plain) = open(&hello.keys, false, SCTR_FINISHED, sseq, &payload[5..])
                else {
                    return fatal();
                };
                let mut expect = hello.rnd.to_vec();
                expect.extend_from_slice(&sseq.to_be_bytes());
                if plain != expect {
                    return fatal();
                }
                // Step 6: the slave's own Finished, under a fresh MSEQ.
                let mseq = u32::from(stream.next_u32() as u16);
                let mut plain = hello.rnd.to_vec();
                plain.extend_from_slice(&mseq.to_be_bytes());
                let sealed = seal(&hello.keys, true, SCTR_FINISHED, mseq, &plain);
                self.session = Some(Session {
                    keys: hello.keys,
                    mseq,
                    sseq,
                });
                let mut out = vec![SCTR_FINISHED];
                out.extend_from_slice(&mseq.to_be_bytes());
                out.extend_from_slice(&sealed);
                meter.deliver(2);
                Unwrapped::Reply(out)
            }
            s if s & 0xfc == SCTR_RECORD => {
                let master = s & PROTECT_MASTER != 0;
                let slave = s & PROTECT_SLAVE != 0;
                if (master || slave) && self.session.is_none() {
                    return fatal();
                }
                if !master {
                    return Unwrapped::Apdu {
                        sctr: s,
                        apdu: payload[1..].to_vec(),
                        protected: false,
                    };
                }
                if payload.len() < 1 + 4 + MAC {
                    return fatal();
                }
                let session = self.session.as_mut().expect("checked above");
                let mseq = u32::from_be_bytes([payload[1], payload[2], payload[3], payload[4]]);
                // §6.4.1: strictly increasing, within TRANS_REPEAT of the
                // last; outside that the channel must be re-established.
                let last = u64::from(session.mseq);
                let got = u64::from(mseq);
                if got <= last || got > last + TRANS_REPEAT {
                    self.session = None;
                    return fatal();
                }
                match open(&session.keys, false, s, mseq, &payload[5..]) {
                    Some(apdu) => {
                        session.mseq = mseq;
                        Unwrapped::Apdu {
                            sctr: s,
                            apdu,
                            protected: true,
                        }
                    }
                    // Table 6-2: integrity violated, and the master retries
                    // under the next MSEQ.
                    None => Unwrapped::Reply(vec![SCTR_ALERT_INTEGRITY]),
                }
            }
            SCTR_ALERT_INTEGRITY => match self.last.take() {
                Some((s, resp)) if self.session.is_some() => Unwrapped::Reply(self.wrap(s, &resp)),
                _ => fatal(),
            },
            SCTR_SAVE_CONTEXT => match &self.session {
                Some(session) => {
                    self.saved = Some(session.clone());
                    Unwrapped::Reply(vec![SCTR_CONTEXT_SAVED])
                }
                None => fatal(),
            },
            SCTR_RESTORE_CONTEXT => match self.saved.take() {
                Some(saved) if payload.len() == 5 => {
                    let mut out = vec![SCTR_CONTEXT_RESTORED];
                    out.extend_from_slice(&saved.mseq.to_be_bytes());
                    self.session = Some(saved);
                    Unwrapped::Reply(out)
                }
                _ => fatal(),
            },
            _ => {
                // A fatal alert from the master, or nonsense: either way the
                // channel is gone.
                self.reset();
                fatal()
            }
        }
    }

    /// Wrap the application's answer to a record under the same `SCTR` the
    /// master used (§6.4.1, Figure 6-8).
    pub(super) fn wrap(&mut self, sctr: u8, resp: &[u8]) -> Vec<u8> {
        if sctr & PROTECT_SLAVE != 0
            && let Some(session) = self.session.as_mut()
        {
            session.sseq = session.sseq.wrapping_add(1);
            let sseq = session.sseq;
            let sealed = seal(&session.keys, true, sctr, sseq, resp);
            self.last = Some((sctr, resp.to_vec()));
            let mut out = vec![sctr];
            out.extend_from_slice(&sseq.to_be_bytes());
            out.extend_from_slice(&sealed);
            return out;
        }
        let mut out = Vec::with_capacity(resp.len() + 1);
        out.push(sctr);
        out.extend_from_slice(resp);
        out
    }

    pub(super) fn save<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        match &self.hello {
            Some(h) => {
                w.write_bool(true)?;
                w.write_bytes(&h.rnd)?;
                w.write_u32(h.sseq)?;
                w.write_bytes(&h.keys)?;
            }
            None => w.write_bool(false)?,
        }
        write_session(w, self.session.as_ref())?;
        write_session(w, self.saved.as_ref())?;
        match &self.last {
            Some((s, resp)) => {
                w.write_bool(true)?;
                w.write_u8(*s)?;
                w.write_bytes(resp)
            }
            None => w.write_bool(false),
        }
    }

    pub(super) fn load<'a, R: Source<'a> + ?Sized>(r: &mut R) -> Result<Prl> {
        let hello = if r.read_bool()? {
            let rnd = fixed::<32>(r.read_bytes()?);
            let sseq = r.read_u32()?;
            let keys = fixed::<40>(r.read_bytes()?);
            Some(Hello { rnd, sseq, keys })
        } else {
            None
        };
        let session = read_session(r)?;
        let saved = read_session(r)?;
        let last = if r.read_bool()? {
            let s = r.read_u8()?;
            Some((s, r.read_bytes()?.to_vec()))
        } else {
            None
        };
        Ok(Prl {
            hello,
            session,
            saved,
            last,
        })
    }
}

fn write_session<S: Sink + ?Sized>(w: &mut S, s: Option<&Session>) -> Result<()> {
    match s {
        Some(s) => {
            w.write_bool(true)?;
            w.write_bytes(&s.keys)?;
            w.write_u32(s.mseq)?;
            w.write_u32(s.sseq)
        }
        None => w.write_bool(false),
    }
}

fn read_session<'a, R: Source<'a> + ?Sized>(r: &mut R) -> Result<Option<Session>> {
    if !r.read_bool()? {
        return Ok(None);
    }
    let keys = fixed::<40>(r.read_bytes()?);
    Ok(Some(Session {
        keys,
        mseq: r.read_u32()?,
        sseq: r.read_u32()?,
    }))
}

/// A snapshot field of a fixed size. A snapshot is untrusted input: a field
/// of the wrong length is zero-filled rather than trusted.
pub(super) fn fixed<const N: usize>(bytes: &[u8]) -> [u8; N] {
    let mut out = [0u8; N];
    if bytes.len() == N {
        out.copy_from_slice(bytes);
    }
    out
}
