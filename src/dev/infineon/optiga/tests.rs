//! Tests for the OPTIGA Trust M model.
//!
//! The host side here is written from the two documents, not from the model:
//! [`Host`] frames, numbers, acknowledges and chains the way IFX I2C §3 – §5
//! say a master does, and its Shielded Connection builds the CCM nonces and
//! associated data from Figures 6-1 to 6-5 with `purecrypto`'s CCM directly,
//! rather than through the model's own `seal`/`open` — a layout both sides got
//! wrong the same way would otherwise pass.

use super::*;

use alloc::vec;
use alloc::vec::Vec;

use purecrypto::cipher::{Aes128, Ccm};
use purecrypto::ec::ecdh::EcdhPrivateKey;
use purecrypto::ec::ecdsa::{EcdsaPrivateKey, EcdsaPublicKey, Signature};
use purecrypto::hash::{Digest, Hmac, Sha256};

use crate::core::entropy::EntropyMeter;
use crate::core::props::Media;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::Wire;

// ---------------------------------------------------------------------------
// A master, from the protocol specification
// ---------------------------------------------------------------------------

/// The CRC of §8.1.2, the "more efficient implementation" — a second
/// algorithm from the same section, so the model's bit loop is checked
/// against something it does not share code with.
fn crc_fast(data: &[u8]) -> u16 {
    let mut seed = 0u16;
    for &c in data {
        let h1 = (seed ^ u16::from(c)) & 0xff;
        let h2 = h1 & 0x0f;
        let h3 = (h2 << 4) ^ h1;
        let h4 = h3 >> 4;
        seed = (((((h3 << 1) ^ h4) << 4) ^ h2) << 3) ^ h4 ^ (seed >> 8);
    }
    seed
}

/// A frame as the master builds it.
fn host_frame(fctr: u8, packet: &[u8]) -> Vec<u8> {
    let mut f = vec![fctr];
    f.extend_from_slice(&(packet.len() as u16).to_be_bytes());
    f.extend_from_slice(packet);
    let crc = crc_fast(&f);
    f.extend_from_slice(&crc.to_be_bytes());
    f
}

/// A shielded session, as the host keeps it.
struct HostSession {
    keys: [u8; 40],
    mseq: u32,
    sseq: u32,
}

/// The CCM of Figures 6-2 to 6-5, built straight from the figures.
fn host_ccm(
    keys: &[u8; 40],
    slave: bool,
    sctr: u8,
    seq: u32,
    data: &[u8],
    seal: bool,
) -> Option<Vec<u8>> {
    // Figure 6-1: MasterEncKey ‖ SlaveEncKey ‖ MasterNonce ‖ SlaveNonce.
    let (k, n) = if slave { (16, 36) } else { (0, 32) };
    let mut key = [0u8; 16];
    key.copy_from_slice(&keys[k..k + 16]);
    let mut nonce = keys[n..n + 4].to_vec();
    nonce.extend_from_slice(&seq.to_be_bytes());
    let ccm: Ccm<Aes128, 8> = Ccm::new(Aes128::new(&key));
    let plain_len = if seal { data.len() } else { data.len() - 8 };
    let mut aad = vec![sctr];
    aad.extend_from_slice(&seq.to_be_bytes());
    aad.push(0x01);
    aad.extend_from_slice(&(plain_len as u16).to_be_bytes());
    if seal {
        let mut buf = data.to_vec();
        let tag = ccm.encrypt(&nonce, &aad, &mut buf);
        buf.extend_from_slice(&tag);
        Some(buf)
    } else {
        let mut buf = data[..plain_len].to_vec();
        let mut tag = [0u8; 8];
        tag.copy_from_slice(&data[plain_len..]);
        ccm.try_decrypt(&nonce, &aad, &mut buf, &tag).ok()?;
        Some(buf)
    }
}

/// An I²C master speaking IFX I2C to the part.
struct Host<'a> {
    bus: &'a I2cBus,
    addr: u8,
    tx_seq: u8,
    rx_seq: u8,
    frame_size: usize,
    presence: bool,
    session: Option<HostSession>,
}

impl<'a> Host<'a> {
    fn new(bus: &'a I2cBus) -> Host<'a> {
        Host {
            bus,
            addr: DEFAULT_ADDRESS,
            tx_seq: 3,
            rx_seq: 3,
            frame_size: 0x115,
            presence: false,
            session: None,
        }
    }

    /// Figure 2-2: address, register, data, stop.
    fn reg_write(&self, r: u8, data: &[u8]) {
        assert_eq!(
            self.bus.start(Address::Seven(self.addr), Direction::Write),
            Ack::Ack
        );
        assert_eq!(self.bus.write(r), Ack::Ack);
        for b in data {
            assert_eq!(self.bus.write(*b), Ack::Ack);
        }
        self.bus.stop();
    }

    /// Figure 2-3: select the register, stop, then read it.
    fn reg_read(&self, r: u8, n: usize) -> Vec<u8> {
        self.reg_write(r, &[]);
        assert_eq!(
            self.bus.start(Address::Seven(self.addr), Direction::Read),
            Ack::Ack
        );
        let mut out = Vec::new();
        for i in 0..n {
            out.push(self.bus.read(if i + 1 == n { Ack::Nack } else { Ack::Ack }));
        }
        self.bus.stop();
        out
    }

    /// `I2C_STATE`: flags and the length of the waiting frame.
    fn state(&self) -> (u8, usize) {
        let s = self.reg_read(reg::I2C_STATE, 4);
        (s[0], usize::from(u16::from_be_bytes([s[2], s[3]])))
    }

    /// The frame waiting in `DATA`, read the way the host library does.
    fn read_frame(&self) -> Vec<u8> {
        let (flags, len) = self.state();
        assert_ne!(flags & STATE_RESP_RDY, 0, "nothing to read");
        let f = self.reg_read(reg::DATA, len);
        assert!(f.len() >= 5);
        let n = f.len();
        assert_eq!(
            crc_fast(&f[..n - 2]).to_be_bytes(),
            [f[n - 2], f[n - 1]],
            "the part's frame checksum"
        );
        f
    }

    fn send_raw(&self, f: &[u8]) {
        self.reg_write(reg::DATA, f);
    }

    fn send_packet(&mut self, packet: &[u8]) {
        self.tx_seq = (self.tx_seq + 1) & 3;
        let f = host_frame((self.tx_seq << 2) | self.rx_seq, packet);
        self.send_raw(&f);
    }

    fn send_ack(&self) {
        self.send_raw(&host_frame(0x80 | self.rx_seq, &[]));
    }

    /// Take a data frame from the part, check its numbering and acknowledge
    /// it; answers the packet.
    fn take_data(&mut self) -> Vec<u8> {
        let f = self.read_frame();
        assert_eq!(f[0] & 0x80, 0, "expected a data frame, got {:#04x}", f[0]);
        let frnr = (f[0] >> 2) & 3;
        assert_eq!(frnr, (self.rx_seq + 1) & 3, "the part's frame number");
        assert_eq!(f[0] & 3, self.tx_seq, "the part acknowledges our frame");
        self.rx_seq = frnr;
        let packet = f[3..f.len() - 2].to_vec();
        self.send_ack();
        packet
    }

    /// Send a payload (chained as §5.1 says) and collect the answer.
    fn transceive(&mut self, payload: &[u8]) -> Vec<u8> {
        let room = self.frame_size - 6;
        let p = if self.presence { PCTR_PRESENCE } else { 0 };
        let pieces: Vec<&[u8]> = if payload.len() <= room {
            vec![payload]
        } else {
            payload.chunks(room).collect()
        };
        let last = pieces.len() - 1;
        for (i, piece) in pieces.iter().enumerate() {
            let chain = match (pieces.len(), i) {
                (1, _) => 0x00,
                (_, 0) => 0x01,
                (_, i) if i == last => 0x04,
                _ => 0x02,
            };
            let mut packet = vec![p | chain];
            packet.extend_from_slice(piece);
            self.send_packet(&packet);
            if i != last {
                let ack = self.read_frame();
                assert_eq!(ack[0], 0x80 | self.tx_seq, "a chain link is acknowledged");
            }
        }
        let mut out = Vec::new();
        loop {
            let packet = self.take_data();
            out.extend_from_slice(&packet[1..]);
            match packet[0] & 0x07 {
                0x00 | 0x04 => return out,
                0x01 | 0x02 => {}
                other => panic!("chain bits {other:#x}"),
            }
        }
    }

    /// One command APDU, plain or through the presentation layer; answers
    /// (Sta, OutData).
    fn apdu(&mut self, cmd: u8, param: u8, data: &[u8]) -> (u8, Vec<u8>) {
        self.apdu_with(cmd, param, data, 0x20)
    }

    fn apdu_with(&mut self, cmd: u8, param: u8, data: &[u8], sctr: u8) -> (u8, Vec<u8>) {
        let mut a = vec![cmd, param];
        a.extend_from_slice(&(data.len() as u16).to_be_bytes());
        a.extend_from_slice(data);
        let resp = if self.presence {
            let payload = self.wrap(sctr, &a);
            let r = self.transceive(&payload);
            self.unwrap(sctr, &r)
        } else {
            self.transceive(&a)
        };
        assert!(resp.len() >= 4, "a response APDU is at least its header");
        let len = usize::from(u16::from_be_bytes([resp[2], resp[3]]));
        assert_eq!(resp.len(), 4 + len, "OutLen covers OutData");
        (resp[0], resp[4..].to_vec())
    }

    /// The SCTR and, for a protected master payload, MSEQ and ciphertext.
    fn wrap(&mut self, sctr: u8, apdu: &[u8]) -> Vec<u8> {
        let mut out = vec![sctr];
        if sctr & 1 != 0 {
            let s = self.session.as_mut().expect("a session");
            s.mseq += 1;
            out.extend_from_slice(&s.mseq.to_be_bytes());
            let keys = s.keys;
            let mseq = s.mseq;
            out.extend_from_slice(&host_ccm(&keys, false, sctr, mseq, apdu, true).unwrap());
        } else {
            out.extend_from_slice(apdu);
        }
        out
    }

    fn unwrap(&mut self, sctr: u8, r: &[u8]) -> Vec<u8> {
        assert_eq!(r[0], sctr, "the part answers under the same SCTR");
        if sctr & 2 == 0 {
            return r[1..].to_vec();
        }
        let s = self.session.as_mut().expect("a session");
        let sseq = u32::from_be_bytes([r[1], r[2], r[3], r[4]]);
        assert!(sseq > s.sseq && sseq <= s.sseq + 3, "SSEQ window");
        s.sseq = sseq;
        host_ccm(&s.keys, true, sctr, sseq, &r[5..], false).expect("the part's record MAC")
    }

    fn open_application(&mut self) {
        let (sta, _) = self.apdu(0xf0, 0x00, &APPLICATION_ID);
        assert_eq!(sta, 0x00, "OpenApplication");
    }

    /// The pre-shared-secret handshake of §6.3.5, from the master's side.
    /// Answers whether it succeeded.
    fn handshake(&mut self, secret: &[u8]) -> bool {
        self.presence = true;
        self.session = None;
        let hello = self.transceive(&[0x00, 0x01]);
        assert_eq!(hello.len(), 38, "Figure 6-6: SCTR, PVER, RND[32], SSEQ[4]");
        assert_eq!(&hello[..2], &[0x00, 0x01]);
        let rnd = &hello[2..34];
        let sseq = u32::from_be_bytes([hello[34], hello[35], hello[36], hello[37]]);
        // MasterSsec ‖ SlaveSsec = TLS PRF("Platform Binding", RND ‖ secret)
        // — keyed by the secret, label and RND as the seed.
        let mut seed = b"Platform Binding".to_vec();
        seed.extend_from_slice(rnd);
        let mut keys = [0u8; 40];
        host_prf(secret, &seed, &mut keys);
        let mut plain = rnd.to_vec();
        plain.extend_from_slice(&sseq.to_be_bytes());
        let mut finished = vec![0x08];
        finished.extend_from_slice(&sseq.to_be_bytes());
        finished.extend_from_slice(&host_ccm(&keys, false, 0x08, sseq, &plain, true).unwrap());
        let reply = self.transceive(&finished);
        if reply.first() != Some(&0x08) {
            return false;
        }
        assert_eq!(reply.len(), 49);
        let mseq = u32::from_be_bytes([reply[1], reply[2], reply[3], reply[4]]);
        let Some(plain) = host_ccm(&keys, true, 0x08, mseq, &reply[5..], false) else {
            return false;
        };
        assert_eq!(&plain[..32], rnd);
        assert_eq!(plain[32..], mseq.to_be_bytes());
        self.session = Some(HostSession { keys, mseq, sseq });
        true
    }
}

/// RFC 5246 §5's P_SHA256, written again for the host.
fn host_prf(secret: &[u8], seed: &[u8], out: &mut [u8]) {
    let mut a = Hmac::<Sha256>::mac(secret, seed).as_ref().to_vec();
    let mut i = 0;
    while i < out.len() {
        let mut h = Hmac::<Sha256>::new(secret);
        h.update(&a);
        h.update(seed);
        let b = h.finalize();
        let n = (out.len() - i).min(32);
        out[i..i + n].copy_from_slice(&b.as_ref()[..n]);
        i += n;
        a = Hmac::<Sha256>::mac(secret, &a).as_ref().to_vec();
    }
}

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

fn build(props: Props) -> (Optiga, Arc<I2cBus>) {
    let dev = Optiga::new(&props).expect("it builds");
    dev.seed_from_path("optiga");
    let bus = Arc::new(I2cBus::new());
    bus.attach(dev.slave()).expect("room on the bus");
    (dev, bus)
}

fn plain() -> (Optiga, Arc<I2cBus>) {
    build(Props::new().with("seed", Value::Uint(7)))
}

fn map(entries: &[(&str, &str)]) -> Value {
    let mut p = Props::new();
    for (k, v) in entries {
        p.insert(*k, Value::Str((*v).into()));
    }
    Value::Map(p)
}

fn tlv(tag: u8, value: &[u8]) -> Vec<u8> {
    let mut out = vec![tag];
    out.extend_from_slice(&(value.len() as u16).to_be_bytes());
    out.extend_from_slice(value);
    out
}

fn last_error(h: &mut Host<'_>) -> u8 {
    let (sta, out) = h.apdu(0x01, 0x00, &[0xf1, 0xc2]);
    assert_eq!(sta, 0);
    out[0]
}

fn save(dev: &Optiga) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("optiga", OPTIGA_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("optiga", OPTIGA_CLASS.name, OPTIGA_CLASS.version)
            .unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(dev: &Optiga, bytes: &[u8]) {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load(
            "optiga",
            OPTIGA_CLASS.name,
            OPTIGA_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    dev.load(&mut chunk.reader()).unwrap();
}

// ---------------------------------------------------------------------------
// The physical and data link layers
// ---------------------------------------------------------------------------

#[test]
fn the_checksum_agrees_with_the_spec_s_second_algorithm() {
    // §8.1.1's bit loop (the model) against §8.1.2's table-free one.
    let samples: [&[u8]; 4] = [
        b"",
        &[0x00, 0x00, 0x05, 0x00, 0x81, 0x00, 0x00, 0x00],
        b"123456789",
        &[0xffu8; 300],
    ];
    for s in samples {
        assert_eq!(fcs(s), crc_fast(s), "{s:02x?}");
    }
    // CRC-16/KERMIT's published check value, which is this CRC with its
    // bytes swapped.
    assert_eq!(fcs(b"123456789"), 0x2189);
    assert_eq!(frame(0x80, &[]), host_frame(0x80, &[]));
}

#[test]
fn the_register_file_reads_as_table_2_1_says() {
    let (_dev, bus) = plain();
    let h = Host::new(&bus);
    // Nothing waiting: SOFT_RESET supported, presentation layer supported.
    assert_eq!(
        h.reg_read(reg::I2C_STATE, 4),
        [STATE_SOFT_RESET, STATE_PRESENT_LAYER, 0, 0]
    );
    assert_eq!(h.reg_read(reg::DATA_REG_LEN, 2), [0x01, 0x15]);
    assert_eq!(h.reg_read(reg::MAX_SCL_FREQU, 4), 400u32.to_be_bytes());
    assert_eq!(h.reg_read(reg::I2C_MODE, 2), [0x00, 0x03]);
    assert_eq!(h.reg_read(reg::PWR_SAVE_TIMEOUT, 4), [0xff; 4]);
    // Note 2: past the end of a register, or no register at all, is 0xFF.
    assert_eq!(h.reg_read(reg::DATA_REG_LEN, 4), [0x01, 0x15, 0xff, 0xff]);
    assert_eq!(h.reg_read(0x7e, 2), [0xff, 0xff]);

    // DATA_REG_LEN: a length the part cannot take reads back as its maximum.
    h.reg_write(reg::DATA_REG_LEN, &[0x02, 0x00]);
    assert_eq!(h.reg_read(reg::DATA_REG_LEN, 2), [0x01, 0x15]);
    h.reg_write(reg::DATA_REG_LEN, &[0x00, 0x40]);
    assert_eq!(h.reg_read(reg::DATA_REG_LEN, 2), [0x00, 0x40]);

    // I2C_MODE Fm+ raises MAX_SCL_FREQU; an invalid mode is ignored.
    h.reg_write(reg::I2C_MODE, &[0x00, 0x04]);
    assert_eq!(h.reg_read(reg::MAX_SCL_FREQU, 4), 1000u32.to_be_bytes());
    h.reg_write(reg::I2C_MODE, &[0x00, 0x07]);
    assert_eq!(h.reg_read(reg::I2C_MODE, 2), [0x00, 0x04]);
}

#[test]
fn base_addr_moves_the_part_and_a_soft_reset_brings_a_volatile_move_back() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.reg_write(reg::BASE_ADDR, &[0x00, 0x31]);
    assert_eq!(bus.start(Address::Seven(0x30), Direction::Write), Ack::Nack);
    bus.stop();
    h.addr = 0x31;
    assert_eq!(dev.address(), Address::Seven(0x31));
    h.reg_write(reg::SOFT_RESET, &[0x00, 0x00]);
    assert_eq!(dev.address(), Address::Seven(0x30));
    h.addr = 0x30;
    // And a persistent one survives it.
    h.reg_write(reg::BASE_ADDR, &[0x80, 0x32]);
    h.addr = 0x32;
    h.reg_write(reg::SOFT_RESET, &[0x00, 0x00]);
    assert_eq!(dev.address(), Address::Seven(0x32));
    h.open_application();
}

#[test]
fn a_command_round_trips_and_reads_the_uid() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    // Before OpenApplication nothing else is available (SRM Table 17, 0x0C).
    let (sta, _) = h.apdu(0x81, 0x00, &[0xe0, 0xc2]);
    assert_eq!(sta, 0xff);
    h.open_application();
    assert_eq!(
        last_error(&mut h),
        0x00,
        "OpenApplication (0xF0) flushed it"
    );
    let (sta, uid) = h.apdu(0x81, 0x00, &[0xe0, 0xc2]);
    assert_eq!(sta, 0x00);
    assert_eq!(uid.len(), 27);
    assert_eq!(uid, dev.uid());
    // Offset and length.
    let (sta, part) = h.apdu(0x81, 0x00, &[0xe0, 0xc2, 0x00, 0x02, 0x00, 0x05]);
    assert_eq!(sta, 0);
    assert_eq!(part, uid[2..7]);
    // The metadata of the UID, as the published object dump shows it.
    let (sta, meta) = h.apdu(0x81, 0x01, &[0xe0, 0xc2]);
    assert_eq!(sta, 0);
    assert_eq!(
        meta,
        [
            0x20, 0x09, 0xc4, 0x01, 0x1b, 0xd0, 0x01, 0xff, 0xd1, 0x01, 0x00
        ]
    );
}

#[test]
fn a_frame_with_a_bad_crc_is_naked_and_its_retransmission_answered() {
    let (_dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();

    let apdu = [0x8c, 0x00, 0x00, 0x02, 0x00, 0x10];
    let mut packet = vec![0x00];
    packet.extend_from_slice(&apdu);
    h.tx_seq = (h.tx_seq + 1) & 3;
    let mut bad = host_frame((h.tx_seq << 2) | h.rx_seq, &packet);
    let n = bad.len();
    bad[n - 1] ^= 0x5a;
    h.send_raw(&bad);
    // Table 3-2: "Checksum incorrect → Send NAK: frame number is last correct
    // frame received + 1" — which is exactly the frame just sent.
    let nak = h.read_frame();
    assert_eq!(nak, host_frame(0xa0 | ((h.rx_seq + 1) & 3), &[]));
    assert_eq!(nak[0] & 3, h.tx_seq, "it names our frame");

    // The master repeats the frame under the same number (§3.4.2).
    h.send_raw(&host_frame((h.tx_seq << 2) | h.rx_seq, &packet));
    let resp = h.take_data();
    assert_eq!(resp[1], 0x00, "GetRandom succeeded");
    assert_eq!(resp.len(), 1 + 4 + 16);

    // The other direction: the master NAKs the part's frame and gets it back
    // byte for byte.
    h.send_packet(&packet);
    let first = h.read_frame();
    h.send_raw(&host_frame(0xa0 | ((h.rx_seq + 1) & 3), &[]));
    let again = h.read_frame();
    assert_eq!(first, again);
}

#[test]
fn a_repeated_frame_gets_the_answer_again_rather_than_a_second_execution() {
    let (_dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    let mut packet = vec![0x00];
    packet.extend_from_slice(&[0x8c, 0x00, 0x00, 0x02, 0x00, 0x08]);
    h.send_packet(&packet);
    let first = h.read_frame();
    // The master lost the answer and sends its frame again, same number.
    h.send_raw(&host_frame((h.tx_seq << 2) | h.rx_seq, &packet));
    let again = h.read_frame();
    assert_eq!(first, again, "the same random bytes, not new ones");
}

#[test]
fn bad_frames_are_refused_by_table_3_2() {
    let (_dev, bus) = plain();
    let h = Host::new(&bus);
    // Too short to be a frame.
    h.send_raw(&[0x00, 0x00]);
    assert_eq!(h.read_frame(), host_frame(0xa0, &[]));
    // LEN disagrees with the frame.
    let mut f = host_frame(0x03, &[0x00, 0xf0]);
    f[2] = 5;
    h.send_raw(&f);
    assert_eq!(h.read_frame(), host_frame(0xa0, &[]));
    // A control frame with a payload is dropped without a word.
    h.send_raw(&host_frame(0x80, &[0x00]));
    assert_eq!(h.state().0 & STATE_RESP_RDY, 0);
}

#[test]
fn the_resync_frame_puts_both_counters_back() {
    let (_dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    h.open_application();
    h.send_raw(&host_frame(0xc0, &[]));
    h.tx_seq = 3;
    h.rx_seq = 3;
    h.open_application();
}

#[test]
fn long_apdus_chain_both_ways() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    // A small frame forces many links.
    h.reg_write(reg::DATA_REG_LEN, &[0x00, 0x40]);
    h.frame_size = 0x40;
    h.open_application();
    let data: Vec<u8> = (0..1500u32).map(|i| (i * 7 + 3) as u8).collect();
    let mut cmd = vec![0xf1, 0xe0, 0x00, 0x00];
    cmd.extend_from_slice(&data);
    let (sta, _) = h.apdu(0x82, 0x00, &cmd);
    assert_eq!(sta, 0x00);
    assert_eq!(dev.object(0xf1e0).unwrap(), data);
    let (sta, back) = h.apdu(0x81, 0x00, &[0xf1, 0xe0]);
    assert_eq!(sta, 0x00);
    assert_eq!(back, data);
}

#[test]
fn a_broken_chain_is_answered_with_a_chaining_error_packet() {
    let (_dev, bus) = plain();
    let mut h = Host::new(&bus);
    // A "first" packet that is not MAX_PACKET_SIZE long (§5.2).
    h.send_packet(&[0x01, 0x81, 0x00, 0x00, 0x02, 0xe0, 0xc2]);
    let packet = h.take_data();
    assert_eq!(packet, [0x07]);
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

#[test]
fn get_random_is_reproducible_from_the_seed() {
    let draw = |seed: u64| {
        let (_dev, bus) = build(Props::new().with("seed", Value::Uint(seed)));
        let mut h = Host::new(&bus);
        h.open_application();
        let (sta, a) = h.apdu(0x8c, 0x00, &[0x00, 0x20]);
        assert_eq!(sta, 0);
        let (sta, b) = h.apdu(0x8c, 0x01, &[0x00, 0x20]);
        assert_eq!(sta, 0);
        assert_ne!(a, b, "a stream, not a constant");
        (a, b)
    };
    assert_eq!(draw(42), draw(42));
    assert_ne!(draw(42), draw(43));

    // Outside 8..=256 is refused.
    let (_dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    assert_eq!(h.apdu(0x8c, 0x00, &[0x00, 0x07]).0, 0xff);
    assert_eq!(last_error(&mut h), err::INVALID_DATA);
    assert_eq!(h.apdu(0x8c, 0x00, &[0x01, 0x01]).0, 0xff);
}

#[test]
fn the_entropy_meter_counts_what_the_host_gets_and_what_the_part_keeps() {
    let (dev, bus) = plain();
    let meter = Device::export(&dev, ExportId::ENTROPY_METER)
        .and_then(|e| EntropyMeter::from_export(&e))
        .expect("the part publishes a meter");
    assert!(Arc::ptr_eq(&meter, dev.entropy_meter()));
    let mut h = Host::new(&bus);
    h.open_application();
    assert_eq!(meter.draws(), 0, "opening the application draws nothing");

    // GetRandom hands its bytes over; a refused length counts nothing.
    assert_eq!(h.apdu(0x8c, 0x00, &[0x00, 0x20]).0, 0);
    assert_eq!(h.apdu(0x8c, 0x00, &[0x00, 0x07]).0, 0xff);
    assert_eq!(
        (meter.draws(), meter.delivered(), meter.internal()),
        (1, 32, 0)
    );

    // A pre-master secret into a session stays inside.
    let mut g = vec![0x00, 0x10, 0xe1, 0x02];
    g.extend_from_slice(&tlv(0x41, &[]));
    assert_eq!(h.apdu(0x8c, 0x04, &g).0, 0);
    assert_eq!(
        (meter.draws(), meter.delivered(), meter.internal()),
        (2, 32, 16)
    );

    // A key into E0F1, then a signature with it: both internal.
    let mut data = tlv(0x01, &[0xe0, 0xf1]);
    data.extend_from_slice(&tlv(0x02, &[0x30]));
    assert_eq!(h.apdu(0xb8, 0x03, &data).0, 0);
    let mut s = tlv(0x01, &[0x5au8; 32]);
    s.extend_from_slice(&tlv(0x03, &[0xe0, 0xf1]));
    assert_eq!(h.apdu(0xb1, 0x11, &s).0, 0);
    assert_eq!(
        (meter.draws(), meter.delivered(), meter.internal()),
        (4, 32, 80)
    );

    // Hibernate returns an eight-byte handle.
    assert_eq!(h.apdu(0xf1, 0x01, &[]).0, 0);
    assert_eq!(
        (meter.draws(), meter.delivered(), meter.internal()),
        (5, 40, 80)
    );

    // The Shielded Connection handshake: RND and SSEQ, then MSEQ, in the
    // clear; the session keys derived from them are not counted again.
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    assert!(h.handshake(&dev.platform_binding_secret()));
    let meter = dev.entropy_meter();
    assert_eq!(
        (meter.draws(), meter.delivered(), meter.internal()),
        (2, 36, 0)
    );
}

#[test]
fn a_counter_linked_object_stops_answering_at_its_threshold() {
    // F1D0's read is "Luc(E120)", E120 counts from 0 to a threshold of 3.
    let (_dev, bus) = build(
        Props::new()
            .with("seed", Value::Uint(1))
            .with(
                "objects",
                map(&[("f1d0", "c0ffee"), ("e120", "0000000000000003")]),
            )
            .with("metadata", map(&[("f1d0", "2005d10340e120")])),
    );
    let mut h = Host::new(&bus);
    h.open_application();
    for i in 1..=3u8 {
        let (sta, out) = h.apdu(0x81, 0x00, &[0xf1, 0xd0]);
        assert_eq!(sta, 0, "read {i}");
        assert_eq!(out, [0xc0, 0xff, 0xee]);
        let (_, c) = h.apdu(0x81, 0x00, &[0xe1, 0x20]);
        assert_eq!(c, [0, 0, 0, i, 0, 0, 0, 3], "the counter advanced");
    }
    let (sta, _) = h.apdu(0x81, 0x00, &[0xf1, 0xd0]);
    assert_eq!(sta, 0xff, "the fourth read is refused");
    assert_eq!(last_error(&mut h), err::ACCESS);
    let (_, c) = h.apdu(0x81, 0x00, &[0xe1, 0x20]);
    assert_eq!(c, [0, 0, 0, 3, 0, 0, 0, 3], "and the counter stays put");
}

#[test]
fn counting_a_counter_freezes_it_at_its_threshold() {
    let (_dev, bus) = build(Props::new().with("objects", map(&[("e121", "0000000000000005")])));
    let mut h = Host::new(&bus);
    h.open_application();
    // Note 12: counted by the value given, set to the threshold on reaching
    // or passing it, and refused after that.
    assert_eq!(h.apdu(0x82, 0x02, &[0xe1, 0x21, 0x00, 0x00, 0x03]).0, 0);
    assert_eq!(h.apdu(0x82, 0x02, &[0xe1, 0x21, 0x00, 0x00, 0x04]).0, 0);
    let (_, c) = h.apdu(0x81, 0x00, &[0xe1, 0x21]);
    assert_eq!(c, [0, 0, 0, 5, 0, 0, 0, 5]);
    assert_eq!(h.apdu(0x82, 0x02, &[0xe1, 0x21, 0x00, 0x00, 0x01]).0, 0xff);
    assert_eq!(last_error(&mut h), err::COUNTER);
    // Counting a byte string is not a thing.
    assert_eq!(h.apdu(0x82, 0x02, &[0xf1, 0xd0, 0x00, 0x00, 0x01]).0, 0xff);
}

#[test]
fn the_last_error_code_keeps_the_highest_and_clears_on_read() {
    let (_dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    // 0x01 (no flush): an unknown OID, then a write past the end.
    assert_eq!(h.apdu(0x01, 0x00, &[0x12, 0x34]).0, 0xff);
    let mut big = vec![0xf1, 0xd0, 0x00, 0x80];
    big.extend_from_slice(&[0u8; 20]);
    assert_eq!(h.apdu(0x02, 0x00, &big).0, 0xff);
    assert_eq!(h.apdu(0x01, 0x00, &[0x12, 0x34]).0, 0xff);
    assert_eq!(last_error(&mut h), err::BOUNDARY, "0x08 beats 0x01");
    assert_eq!(last_error(&mut h), 0x00, "and reading cleared it");
    // A command with the MSB set flushes it before it runs.
    assert_eq!(h.apdu(0x01, 0x00, &[0x12, 0x34]).0, 0xff);
    assert_eq!(h.apdu(0x81, 0x00, &[0xe0, 0xc2]).0, 0x00);
    assert_eq!(last_error(&mut h), 0x00);
}

#[test]
fn life_cycle_only_goes_forward_and_operational_freezes_the_metadata() {
    let (_dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    // While LcsO < op the change condition can be rewritten…
    assert_eq!(
        h.apdu(
            0x82,
            0x01,
            &[0xf1, 0xd1, 0x00, 0x00, 0x20, 0x03, 0xd0, 0x01, 0x00]
        )
        .0,
        0x00
    );
    // …and the life cycle moved forward.
    assert_eq!(
        h.apdu(
            0x82,
            0x01,
            &[0xf1, 0xd1, 0x00, 0x00, 0x20, 0x03, 0xc0, 0x01, 0x07]
        )
        .0,
        0x00
    );
    let (_, meta) = h.apdu(0x81, 0x01, &[0xf1, 0xd1]);
    assert_eq!(
        meta,
        [
            0x20, 0x0f, 0xc0, 0x01, 0x07, 0xc4, 0x01, 0x8c, 0xc5, 0x01, 0x00, 0xd0, 0x01, 0x00,
            0xd1, 0x01, 0x00
        ]
    );
    // Once operational, the access conditions are frozen…
    assert_eq!(
        h.apdu(
            0x82,
            0x01,
            &[0xf1, 0xd1, 0x00, 0x00, 0x20, 0x03, 0xd1, 0x01, 0xff]
        )
        .0,
        0xff
    );
    assert_eq!(last_error(&mut h), err::ACCESS);
    // …the state cannot go back…
    assert_eq!(
        h.apdu(
            0x82,
            0x01,
            &[0xf1, 0xd1, 0x00, 0x00, 0x20, 0x03, 0xc0, 0x01, 0x03]
        )
        .0,
        0xff
    );
    // …and the max size is never writable.
    assert_eq!(
        h.apdu(
            0x82,
            0x01,
            &[0xf1, 0xd2, 0x00, 0x00, 0x20, 0x03, 0xc4, 0x01, 0x10]
        )
        .0,
        0xff
    );
    // The object's own change AC, now ALW, still lets data in.
    assert_eq!(h.apdu(0x82, 0x00, &[0xf1, 0xd1, 0x00, 0x00, 0xaa]).0, 0x00);

    // The application's life cycle register only goes forward too.
    assert_eq!(h.apdu(0x82, 0x00, &[0xf1, 0xc0, 0x00, 0x00, 0x07]).0, 0x00);
    assert_eq!(h.apdu(0x82, 0x00, &[0xf1, 0xc0, 0x00, 0x00, 0x03]).0, 0xff);
}

#[test]
fn keys_are_never_data_and_the_device_key_signs_for_its_certificate() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    assert_eq!(h.apdu(0x81, 0x00, &[0xe0, 0xf0]).0, 0xff);
    assert_eq!(last_error(&mut h), err::ACCESS);

    // CalcSign with E0F0 (usage Auth): ECDSA, checked by an independent
    // verifier against the key the certificate names.
    let digest = Sha256::digest(b"attest me");
    let mut data = tlv(0x01, digest.as_ref());
    data.extend_from_slice(&tlv(0x03, &[0xe0, 0xf0]));
    let (sta, sig) = h.apdu(0xb1, 0x11, &data);
    assert_eq!(sta, 0);
    let public = dev.public_key(0xe0f0).unwrap();
    let key = EcdsaPublicKey::from_sec1(&public).unwrap();
    let raw = der_pair(&sig);
    key.verify_prehash(digest.as_ref(), &Signature::from_bytes(&raw))
        .expect("a valid ECDSA signature");

    // The certificate in E0E0 carries that key and verifies under the CA.
    let cert = dev.object(0xe0e0).unwrap();
    let (tbs, sig) = split_cert(&cert);
    assert!(
        tbs.windows(65).any(|w| w == public),
        "the device key is in the certificate"
    );
    let ca = EcdsaPublicKey::from_sec1(&dev.ca_public_key()).unwrap();
    ca.verify::<Sha256>(&tbs, &Signature::from_bytes(&sig))
        .expect("the CA signed it");
}

/// r ‖ s out of two DER INTEGERs.
fn der_pair(der: &[u8]) -> [u8; 64] {
    let mut out = [0u8; 64];
    let mut at = 0;
    for half in 0..2 {
        assert_eq!(der[at], 0x02);
        let len = usize::from(der[at + 1]);
        let mut v = &der[at + 2..at + 2 + len];
        while v.len() > 32 {
            assert_eq!(v[0], 0);
            v = &v[1..];
        }
        out[half * 32 + 32 - v.len()..half * 32 + 32].copy_from_slice(v);
        at += 2 + len;
    }
    assert_eq!(at, der.len());
    out
}

/// One DER element: (tag, header length, body length).
fn der_head(b: &[u8]) -> (u8, usize, usize) {
    let tag = b[0];
    match b[1] {
        n if n < 0x80 => (tag, 2, usize::from(n)),
        0x81 => (tag, 3, usize::from(b[2])),
        0x82 => (tag, 4, usize::from(u16::from_be_bytes([b[2], b[3]]))),
        _ => panic!("long DER length"),
    }
}

/// The TBS bytes and the signature out of an X.509 certificate.
fn split_cert(cert: &[u8]) -> (Vec<u8>, [u8; 64]) {
    let (t, h, n) = der_head(cert);
    assert_eq!(t, 0x30);
    assert_eq!(h + n, cert.len());
    let body = &cert[h..];
    let (t, th, tn) = der_head(body);
    assert_eq!(t, 0x30);
    let tbs = body[..th + tn].to_vec();
    let rest = &body[th + tn..];
    let (_, ah, an) = der_head(rest);
    let rest = &rest[ah + an..];
    let (t, bh, bn) = der_head(rest);
    assert_eq!(t, 0x03);
    let bits = &rest[bh..bh + bn];
    assert_eq!(bits[0], 0);
    let (t, sh, _) = der_head(&bits[1..]);
    assert_eq!(t, 0x30);
    (tbs, der_pair(&bits[1 + sh..]))
}

#[test]
fn genkeypair_signs_verifies_and_agrees_on_a_secret() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    // A key in E0F1 with Sign | KeyAgree.
    let mut data = tlv(0x01, &[0xe0, 0xf1]);
    data.extend_from_slice(&tlv(0x02, &[0x30]));
    let (sta, out) = h.apdu(0xb8, 0x03, &data);
    assert_eq!(sta, 0);
    assert_eq!(&out[..3], &[0x02, 0x00, 0x44]);
    let pub_der = out[3..].to_vec();
    assert_eq!(&pub_der[..4], &[0x03, 0x42, 0x00, 0x04]);
    assert_eq!(pub_der[3..], dev.public_key(0xe0f1).unwrap());

    // The device's VerifySign accepts its own signature and refuses a
    // tampered digest.
    let digest = [0x5au8; 32];
    let mut s = tlv(0x01, &digest);
    s.extend_from_slice(&tlv(0x03, &[0xe0, 0xf1]));
    let (sta, sig) = h.apdu(0xb1, 0x11, &s);
    assert_eq!(sta, 0);
    let mut v = tlv(0x01, &digest);
    v.extend_from_slice(&tlv(0x02, &sig));
    v.extend_from_slice(&tlv(0x05, &[0x03]));
    v.extend_from_slice(&tlv(0x06, &pub_der));
    assert_eq!(h.apdu(0xb2, 0x11, &v).0, 0x00);
    let mut bad = v.clone();
    bad[3] ^= 1;
    assert_eq!(h.apdu(0xb2, 0x11, &bad).0, 0xff);
    assert_eq!(last_error(&mut h), err::SIGNATURE);

    // ECDH against a host key: both sides land on the same secret.
    let mut seed = Stream::new(99);
    let mut k = [0u8; 32];
    let host = loop {
        seed.fill(&mut k);
        if let Ok(key) = EcdhPrivateKey::from_bytes(&k) {
            break key;
        }
    };
    let host_pub = host.public_key().to_sec1();
    let mut e = tlv(0x01, &[0xe0, 0xf1]);
    e.extend_from_slice(&tlv(0x05, &[0x03]));
    e.extend_from_slice(&tlv(0x06, &public_key_der(&host_pub)));
    e.extend_from_slice(&tlv(0x07, &[]));
    let (sta, shared) = h.apdu(0xb3, 0x01, &e);
    assert_eq!(sta, 0);
    let device_pub = EcdsaPublicKey::from_sec1(&dev.public_key(0xe0f1).unwrap()).unwrap();
    assert_eq!(shared, host.diffie_hellman(&device_pub).unwrap());

    // The device key's usage is Auth only: no key agreement with it.
    let mut e0 = tlv(0x01, &[0xe0, 0xf0]);
    e0.extend_from_slice(&e[5..]);
    assert_eq!(h.apdu(0xb3, 0x01, &e0).0, 0xff);
    assert_eq!(last_error(&mut h), err::ACCESS);
}

#[test]
fn derive_key_matches_the_published_tls_prf_sha256_vector() {
    // The widely used TLS 1.2 PRF test vector (secret 9bbe436b…, label
    // "test label", seed a0ba9f93…), checked here against p_hash directly —
    // and the same value recomputed by Python's hmac module when this test
    // was written.
    let secret = [
        0x9b, 0xbe, 0x43, 0x6b, 0xa9, 0x40, 0xf0, 0x17, 0xb1, 0x76, 0x52, 0x84, 0x9a, 0x71, 0xdb,
        0x35,
    ];
    let mut seed = b"test label".to_vec();
    seed.extend_from_slice(&[
        0xa0, 0xba, 0x9f, 0x93, 0x6c, 0xda, 0x31, 0x18, 0x27, 0xa6, 0xf7, 0x96, 0xff, 0xd5, 0x19,
        0x8c,
    ]);
    let mut out = [0u8; 16];
    p_hash::<Sha256>(&secret, &seed, &mut out);
    assert_eq!(
        out,
        [
            0xe3, 0xf2, 0x29, 0xba, 0x72, 0x7b, 0xe1, 0x7b, 0x8d, 0x12, 0x26, 0x20, 0x55, 0x7c,
            0xd4, 0x53
        ]
    );

    // The same through DeriveKey, from a PRESSEC data object.
    let mut secret64 = String::new();
    for b in secret {
        secret64.push_str(&alloc::format!("{b:02x}"));
    }
    let (_dev, bus) = build(
        Props::new()
            .with("objects", map(&[("f1d4", &secret64)]))
            .with("metadata", map(&[("f1d4", "2006d30100e80121")])),
    );
    let mut h = Host::new(&bus);
    h.open_application();
    let mut d = tlv(0x01, &[0xf1, 0xd4]);
    d.extend_from_slice(&tlv(0x02, &seed));
    d.extend_from_slice(&tlv(0x03, &[0x00, 0x10]));
    d.extend_from_slice(&tlv(0x07, &[]));
    let (sta, derived) = h.apdu(0xb4, 0x01, &d);
    assert_eq!(sta, 0);
    assert_eq!(derived, out);
}

#[test]
fn calc_hash_runs_sequences_and_hashes_data_objects() {
    let (_dev, bus) = build(Props::new().with("objects", map(&[("f1d0", "616263")])));
    let mut h = Host::new(&bus);
    h.open_application();
    let expect = Sha256::digest(b"abcdef");
    assert_eq!(h.apdu(0xb0, 0xe2, &tlv(0x00, b"abc")).0, 0);
    let (sta, out) = h.apdu(0xb0, 0xe2, &tlv(0x03, b"def"));
    assert_eq!(sta, 0);
    assert_eq!(out, tlv(0x01, expect.as_ref()));
    // Continue without a start is out of sequence.
    assert_eq!(h.apdu(0xb0, 0xe2, &tlv(0x02, b"x")).0, 0xff);
    assert_eq!(last_error(&mut h), err::SEQUENCE);
    // Out of a data object: OID, offset, length.
    let (sta, out) = h.apdu(0xb0, 0xe2, &tlv(0x11, &[0xf1, 0xd0, 0, 0, 0, 3]));
    assert_eq!(sta, 0);
    assert_eq!(out, tlv(0x01, Sha256::digest(b"abc").as_ref()));
}

/// A part with an AUTOREF secret in F1D5 and F1D6 readable and writable only
/// under Auto(F1D5).
fn auto_part() -> (Optiga, Arc<I2cBus>) {
    build(
        Props::new()
            .with(
                "objects",
                map(&[
                    ("f1d5", "00112233445566778899aabbccddeeff"),
                    ("f1d6", "5ec2e7"),
                ]),
            )
            .with(
                "metadata",
                map(&[
                    ("f1d5", "2006d30100e80131"),
                    ("f1d6", "200ad10323f1d5d00323f1d5"),
                ]),
            ),
    )
}

fn auto_key() -> Vec<u8> {
    (0..16).map(|i| (i as u8) * 0x11).collect()
}

/// `GetRandom` of `n` bytes into session E100 with `optional` prepended
/// (`optiga_crypt_generate_auth_code`); returns the auth code the session
/// now holds, optional data ‖ random.
fn auth_code(h: &mut Host<'_>, optional: &[u8], n: u16) -> Vec<u8> {
    let mut g = n.to_be_bytes().to_vec();
    g.extend_from_slice(&[0xe1, 0x00]);
    g.extend_from_slice(&tlv(0x41, optional));
    let (sta, random) = h.apdu(0x8c, 0x00, &g);
    assert_eq!(sta, 0);
    let mut code = optional.to_vec();
    code.extend_from_slice(&random);
    code
}

/// `DecryptSym` HMAC-SHA256 verify against F1D5, as `optiga_cmd.c` builds
/// it: tag 0x01 = session OID ‖ input data, tag 0x43 = the host's MAC.
fn hmac_verify(input: &[u8], mac: &[u8]) -> Vec<u8> {
    let mut d = vec![0xf1, 0xd5];
    let mut body = vec![0xe1, 0x00];
    body.extend_from_slice(input);
    d.extend_from_slice(&tlv(0x01, &body));
    d.extend_from_slice(&tlv(0x43, mac));
    d
}

#[test]
fn hmac_authorization_achieves_an_auto_state() {
    let (_dev, bus) = auto_part();
    let mut h = Host::new(&bus);
    h.open_application();
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd6]).0, 0xff, "not yet");
    assert_eq!(last_error(&mut h), err::ACCESS);

    // Input data = optional data ‖ random ‖ arbitrary data, MACed as is.
    let mut input = auth_code(&mut h, b"pre", 0x20);
    input.extend_from_slice(b"user");
    let mac = Hmac::<Sha256>::mac(&auto_key(), &input);
    assert_eq!(
        h.apdu(0x95, 0x20, &hmac_verify(&input, mac.as_ref())).0,
        0x00
    );
    let (sta, out) = h.apdu(0x81, 0x00, &[0xf1, 0xd6]);
    assert_eq!(sta, 0);
    assert_eq!(out, [0x5e, 0xc2, 0xe7]);
    // The random is spent: the same verification again is refused, and the
    // failure takes the Auto state away (DecryptSym note 4).
    assert_eq!(
        h.apdu(0x95, 0x20, &hmac_verify(&input, mac.as_ref())).0,
        0xff
    );
    assert_eq!(last_error(&mut h), err::AUTHORIZATION);
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd6]).0, 0xff);
}

#[test]
fn hmac_authorization_as_a_production_host_sends_it() {
    // Issue #155's wire trace: a 16-byte random, no optional data, no
    // arbitrary data; the MAC is HMAC-SHA256(secret, R), not over R ‖ R.
    let (_dev, bus) = auto_part();
    let mut h = Host::new(&bus);
    h.open_application();
    let r = auth_code(&mut h, &[], 0x10);
    let mac = Hmac::<Sha256>::mac(&auto_key(), &r);
    let d = hmac_verify(&r, mac.as_ref());
    assert_eq!(d.len(), 0x3a, "the trace's InLen");
    assert_eq!(h.apdu(0x95, 0x20, &d).0, 0x00);
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd6]).1, [0x5e, 0xc2, 0xe7]);
}

#[test]
fn hmac_authorization_refuses_a_wrong_mac_or_a_missing_challenge() {
    let (_dev, bus) = auto_part();
    let mut h = Host::new(&bus);
    h.open_application();
    let key = auto_key();

    // A wrong MAC: refused, and the challenge is spent.
    let input = auth_code(&mut h, b"pre", 0x20);
    let mac = Hmac::<Sha256>::mac(&key, &input);
    assert_eq!(h.apdu(0x95, 0x20, &hmac_verify(&input, &[0u8; 32])).0, 0xff);
    assert_eq!(last_error(&mut h), err::AUTHORIZATION);
    assert_eq!(
        h.apdu(0x95, 0x20, &hmac_verify(&input, mac.as_ref())).0,
        0xff,
        "the random expired"
    );
    assert_eq!(last_error(&mut h), err::AUTHORIZATION);

    // The right key over input that does not begin with the auth code (the
    // auth code MACed in front of it, as the old model read it) is refused.
    let code = auth_code(&mut h, b"pre", 0x20);
    let input = b"user".to_vec();
    let mut both = code.clone();
    both.extend_from_slice(&input);
    let mac = Hmac::<Sha256>::mac(&key, &both);
    assert_eq!(
        h.apdu(0x95, 0x20, &hmac_verify(&input, mac.as_ref())).0,
        0xff
    );
    assert_eq!(last_error(&mut h), err::AUTHORIZATION);

    // A MAC under another key over the right input.
    let input = auth_code(&mut h, &[], 0x10);
    let mac = Hmac::<Sha256>::mac(&[0u8; 16], &input);
    assert_eq!(
        h.apdu(0x95, 0x20, &hmac_verify(&input, mac.as_ref())).0,
        0xff
    );
    assert_eq!(last_error(&mut h), err::AUTHORIZATION);
    assert_eq!(
        h.apdu(0x81, 0x00, &[0xf1, 0xd6]).0,
        0xff,
        "never authorized"
    );

    // A session holding a key pair is no challenge, and the refusal leaves
    // the key where it was.
    let mut keygen = tlv(0x01, &[0xe1, 0x00]);
    keygen.extend_from_slice(&tlv(0x02, &[0x10]));
    assert_eq!(h.apdu(0xb8, 0x03, &keygen).0, 0);
    assert_eq!(h.apdu(0x95, 0x20, &hmac_verify(b"", &[0u8; 32])).0, 0xff);
    assert_eq!(last_error(&mut h), err::AUTHORIZATION);
    let mut s = tlv(0x01, &[0x5a; 32]);
    s.extend_from_slice(&tlv(0x03, &[0xe1, 0x00]));
    assert_eq!(h.apdu(0xb1, 0x11, &s).0, 0, "the session key survived");
}

#[test]
fn the_auto_state_gates_its_access_conditions_and_clears() {
    let (_dev, bus) = auto_part();
    let mut h = Host::new(&bus);
    h.open_application();
    let write = [0xf1, 0xd6, 0x00, 0x00, 0xab];
    assert_eq!(h.apdu(0x82, 0x00, &write).0, 0xff, "CHA = Auto(F1D5)");
    assert_eq!(last_error(&mut h), err::ACCESS);

    let authorize = |h: &mut Host<'_>| {
        let input = auth_code(h, &[], 0x10);
        let mac = Hmac::<Sha256>::mac(&auto_key(), &input);
        assert_eq!(
            h.apdu(0x95, 0x20, &hmac_verify(&input, mac.as_ref())).0,
            0x00
        );
    };
    authorize(&mut h);
    assert_eq!(h.apdu(0x82, 0x00, &write).0, 0x00);
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd6]).1, [0xab, 0xc2, 0xe7]);

    // `optiga_crypt_clear_auto_state`: the session OID and no verification
    // value.
    let mut clear = vec![0xf1, 0xd5];
    clear.extend_from_slice(&tlv(0x01, &[0xe1, 0x00]));
    assert_eq!(h.apdu(0x95, 0x20, &clear).0, 0x00);
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd6]).0, 0xff);
    assert_eq!(h.apdu(0x82, 0x00, &write).0, 0xff);

    // Issue #155's second trace, empty tags and no session: an empty input
    // is malformed (note 36), and any failure clears the Auto state (note 4).
    authorize(&mut h);
    let mut empty = vec![0xf1, 0xd5];
    empty.extend_from_slice(&tlv(0x01, &[]));
    empty.extend_from_slice(&tlv(0x43, &[]));
    assert_eq!(h.apdu(0x95, 0x20, &empty).0, 0xff);
    assert_eq!(last_error(&mut h), err::INVALID_LENGTH);
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd6]).0, 0xff);

    // A failure against another reference leaves this one's state alone.
    authorize(&mut h);
    let mut other = vec![0xf1, 0xd7];
    other.extend_from_slice(&tlv(0x01, &[0xe1, 0x00]));
    other.extend_from_slice(&tlv(0x43, &[0u8; 32]));
    assert_eq!(h.apdu(0x95, 0x20, &other).0, 0xff);
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd6]).0, 0x00);
}

#[test]
fn an_auto_state_round_trips_through_a_snapshot() {
    let (dev, bus) = auto_part();
    let mut h = Host::new(&bus);
    h.open_application();
    let input = auth_code(&mut h, &[], 0x10);
    let mac = Hmac::<Sha256>::mac(&auto_key(), &input);
    assert_eq!(
        h.apdu(0x95, 0x20, &hmac_verify(&input, mac.as_ref())).0,
        0x00
    );
    // And a challenge still pending alongside it.
    let pending = auth_code(&mut h, b"x", 0x10);

    let bytes = save(&dev);
    let (other, bus2) = auto_part();
    restore(&other, &bytes);
    assert_eq!(save(&other), bytes, "an identical chunk");

    let mut h2 = Host::new(&bus2);
    h2.tx_seq = h.tx_seq;
    h2.rx_seq = h.rx_seq;
    assert_eq!(h2.apdu(0x81, 0x00, &[0xf1, 0xd6]).1, [0x5e, 0xc2, 0xe7]);
    let mac = Hmac::<Sha256>::mac(&auto_key(), &pending);
    assert_eq!(
        h2.apdu(0x95, 0x20, &hmac_verify(&pending, mac.as_ref())).0,
        0x00
    );
}

#[test]
fn encrypt_sym_hmac_and_aes_agree_with_independent_primitives() {
    let (_dev, bus) = build(
        Props::new()
            .with("objects", map(&[("f1d7", "0102030405060708")]))
            .with("metadata", map(&[("f1d7", "2006d30100e80121")])),
    );
    let mut h = Host::new(&bus);
    h.open_application();
    // HMAC-SHA256 in two pieces: start, then final.
    let mut start = vec![0xf1, 0xd7];
    start.extend_from_slice(&tlv(0x00, b"hello "));
    assert_eq!(h.apdu(0x94, 0x20, &start), (0x00, Vec::new()));
    let mut fin = vec![0xf1, 0xd7];
    fin.extend_from_slice(&tlv(0x03, b"world"));
    let (sta, out) = h.apdu(0x94, 0x20, &fin);
    assert_eq!(sta, 0);
    let expect = Hmac::<Sha256>::mac(&[1, 2, 3, 4, 5, 6, 7, 8], b"hello world");
    assert_eq!(out, tlv(0x61, expect.as_ref()));

    // GenSymKey into E200 needs its change condition opened first.
    assert_eq!(
        h.apdu(
            0xb9,
            0x81,
            &[0x01, 0x00, 0x02, 0xe2, 0x00, 0x02, 0x00, 0x01, 0x02]
        )
        .0,
        0xff
    );
    assert_eq!(
        h.apdu(
            0x82,
            0x01,
            &[0xe2, 0x00, 0x00, 0x00, 0x20, 0x03, 0xd0, 0x01, 0x00]
        )
        .0,
        0x00
    );
    assert_eq!(
        h.apdu(
            0xb9,
            0x81,
            &[0x01, 0x00, 0x02, 0xe2, 0x00, 0x02, 0x00, 0x01, 0x02]
        )
        .0,
        0x00
    );
    // ECB encrypt then decrypt is the identity.
    let block = [0x42u8; 32];
    let mut e = vec![0xe2, 0x00];
    e.extend_from_slice(&tlv(0x01, &block));
    let (sta, ct) = h.apdu(0x94, 0x08, &e);
    assert_eq!(sta, 0);
    assert_eq!(&ct[..3], &[0x61, 0x00, 0x20]);
    assert_eq!(ct[3..19], ct[19..35], "ECB: equal blocks encrypt equally");
    let mut d = vec![0xe2, 0x00];
    d.extend_from_slice(&tlv(0x01, &ct[3..]));
    let (sta, pt) = h.apdu(0x95, 0x08, &d);
    assert_eq!(sta, 0);
    assert_eq!(pt, tlv(0x61, &block));
    // CBC with an IV: blocks no longer repeat, and it decrypts back.
    let mut e = vec![0xe2, 0x00];
    e.extend_from_slice(&tlv(0x01, &block));
    e.extend_from_slice(&tlv(0x41, &[7u8; 16]));
    let (_, ct) = h.apdu(0x94, 0x09, &e);
    assert_ne!(ct[3..19], ct[19..35]);
    let mut d = vec![0xe2, 0x00];
    d.extend_from_slice(&tlv(0x01, &ct[3..]));
    d.extend_from_slice(&tlv(0x41, &[7u8; 16]));
    assert_eq!(h.apdu(0x95, 0x09, &d).1, tlv(0x61, &block));
}

#[test]
fn a_v1_has_no_symmetric_commands() {
    let (_dev, bus) = build(Props::new().with("version", Value::Str("v1".into())));
    let mut h = Host::new(&bus);
    h.open_application();
    assert_eq!(
        h.apdu(0x94, 0x20, &[0xf1, 0xd0, 0x01, 0x00, 0x01, 0x00]).0,
        0xff
    );
    assert_eq!(last_error(&mut h), err::INVALID_COMMAND);
    assert_eq!(h.apdu(0x81, 0x00, &[0xe2, 0x00]).0, 0xff);
    assert_eq!(last_error(&mut h), err::INVALID_OID);
}

#[test]
fn hibernate_and_restore_keep_the_sessions() {
    let (_dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    let mut g = vec![0x00, 0x10, 0xe1, 0x02];
    g.extend_from_slice(&tlv(0x41, &[]));
    assert_eq!(h.apdu(0x8c, 0x00, &g).0, 0);
    let (sta, handle) = h.apdu(0xf1, 0x01, &[]);
    assert_eq!(sta, 0);
    assert_eq!(handle.len(), 8);
    // Closed: nothing works but OpenApplication.
    assert_eq!(h.apdu(0x81, 0x00, &[0xe0, 0xc2]).0, 0xff);
    // A wrong handle flushes the saved context and fails…
    let mut open = APPLICATION_ID.to_vec();
    open.extend_from_slice(&[0u8; 8]);
    assert_eq!(h.apdu(0xf0, 0x01, &open).0, 0xff);
    let mut open = APPLICATION_ID.to_vec();
    open.extend_from_slice(&handle);
    assert_eq!(
        h.apdu(0xf0, 0x01, &open).0,
        0xff,
        "…so the right one no longer works"
    );

    // Again, this time restoring properly.
    h.open_application();
    assert_eq!(h.apdu(0x8c, 0x00, &g).0, 0);
    let (_, handle) = h.apdu(0xf1, 0x01, &[]);
    let mut open = APPLICATION_ID.to_vec();
    open.extend_from_slice(&handle);
    assert_eq!(h.apdu(0xf0, 0x01, &open).0, 0x00);
}

// ---------------------------------------------------------------------------
// The Shielded Connection
// ---------------------------------------------------------------------------

#[test]
fn a_shielded_connection_with_the_pre_shared_secret_succeeds() {
    let (dev, bus) = plain();
    let secret = dev.platform_binding_secret();
    assert_eq!(secret.len(), 64);
    let mut h = Host::new(&bus);
    assert!(h.handshake(&secret), "the handshake completes");
    assert!(dev.shielded());
    // Fully protected records, several in a row, so the sequence numbers
    // have to move in step.
    for _ in 0..4 {
        let (sta, _) = h.apdu_with(0xf0, 0x00, &APPLICATION_ID, 0x23);
        assert_eq!(sta, 0);
    }
    let (sta, uid) = h.apdu_with(0x81, 0x00, &[0xe0, 0xc2], 0x23);
    assert_eq!(sta, 0);
    assert_eq!(uid, dev.uid());
    // Each direction on its own.
    assert_eq!(h.apdu_with(0x81, 0x00, &[0xe0, 0xc2], 0x21).1, dev.uid());
    assert_eq!(h.apdu_with(0x81, 0x00, &[0xe0, 0xc2], 0x22).1, dev.uid());
    assert_eq!(h.apdu_with(0x81, 0x00, &[0xe0, 0xc2], 0x20).1, dev.uid());
}

#[test]
fn a_shielded_connection_with_the_wrong_secret_fails() {
    let (dev, bus) = plain();
    let mut secret = dev.platform_binding_secret();
    secret[0] ^= 0x80;
    let mut h = Host::new(&bus);
    assert!(
        !h.handshake(&secret),
        "the part refuses the Finished message"
    );
    assert!(!dev.shielded());
    // And a protected record without a session is a fatal alert.
    h.presence = true;
    let r = h.transceive(&[0x23, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(r, [0x40]);
}

#[test]
fn a_tampered_protected_record_is_reported_and_its_retry_accepted() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    assert!(h.handshake(&dev.platform_binding_secret()));
    let mut a = vec![0xf0, 0x00, 0x00, 0x10];
    a.extend_from_slice(&APPLICATION_ID);
    let mut payload = h.wrap(0x23, &a);
    let n = payload.len();
    payload[n - 1] ^= 1;
    let r = h.transceive(&payload);
    assert_eq!(r, [0x44], "Table 6-2: integrity violated");
    // The retry goes under the next MSEQ (footnote 2).
    let (sta, _) = h.apdu_with(0xf0, 0x00, &APPLICATION_ID, 0x23);
    assert_eq!(sta, 0);
}

#[test]
fn conf_of_the_binding_secret_demands_a_protected_exchange() {
    // F1D8 readable only under Conf(E140): the response must be protected.
    let (dev, bus) = build(
        Props::new()
            .with("objects", map(&[("f1d8", "7072697661746521")]))
            .with("metadata", map(&[("f1d8", "2005d10320e140")])),
    );
    let mut h = Host::new(&bus);
    h.open_application();
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd8]).0, 0xff);
    assert!(h.handshake(&dev.platform_binding_secret()));
    h.apdu_with(0xf0, 0x00, &APPLICATION_ID, 0x20);
    assert_eq!(h.apdu_with(0x81, 0x00, &[0xf1, 0xd8], 0x21).0, 0xff);
    let (sta, out) = h.apdu_with(0x81, 0x00, &[0xf1, 0xd8], 0x22);
    assert_eq!(sta, 0);
    assert_eq!(out, b"private!");
    // EncryptSym needs its command protected once the layer is in use.
    let mut e = vec![0xf1, 0xd0];
    e.extend_from_slice(&tlv(0x01, b"x"));
    assert_eq!(h.apdu_with(0x94, 0x20, &e, 0x22).0, 0xff);
}

// ---------------------------------------------------------------------------
// Provisioning, determinism and snapshots
// ---------------------------------------------------------------------------

#[test]
fn provisioning_is_deterministic_per_board_and_per_instance() {
    let make = |seed: u64, path: &str| {
        let dev = Optiga::new(&Props::new().with("seed", Value::Uint(seed))).unwrap();
        dev.seed_from_path(path);
        (
            dev.uid(),
            dev.public_key(0xe0f0).unwrap(),
            dev.platform_binding_secret(),
            dev.object(0xe0e0).unwrap(),
            dev.ca_public_key(),
        )
    };
    let a = make(5, "board/se");
    assert_eq!(a, make(5, "board/se"), "same seed, same path: same part");
    let b = make(5, "board/se2");
    assert_ne!(a.0, b.0, "another instance, another UID");
    assert_ne!(a.1, b.1, "and another key");
    assert_eq!(a.4, b.4, "but the same board CA");
    assert_ne!(a.4, make(6, "board/se").4);
}

#[test]
fn provisioning_properties_override_the_factory() {
    let key = "c9afa9d845ba75166b5c215767b1d6934e50c3db36e89b127b8a622b120f6721";
    let pbs = "11".repeat(64);
    let dev = Optiga::new(
        &Props::new()
            .with("pbs", Value::Str(pbs.clone()))
            .with("keys", map(&[("e0f0", key), ("e0f2", "generate")]))
            .with(
                "cert",
                Value::Media(Media::new("cert", alloc::vec![0x30, 0x00])),
            ),
    )
    .unwrap();
    dev.seed_from_path("x");
    assert_eq!(dev.platform_binding_secret(), vec![0x11; 64]);
    let k = EcdsaPrivateKey::from_bytes(&link::fixed::<32>(&hex(key, "k").unwrap())).unwrap();
    assert_eq!(dev.public_key(0xe0f0).unwrap(), k.public_key().to_sec1());
    assert!(dev.public_key(0xe0f2).is_some());
    assert_eq!(dev.object(0xe0e0).unwrap(), [0x30, 0x00]);

    // Bad provisioning is a construction error.
    for props in [
        Props::new().with("objects", map(&[("f1d0", "zz")])),
        Props::new().with("objects", map(&[("abcd", "00")])),
        Props::new().with("objects", map(&[("f1d0", &"00".repeat(141))])),
        Props::new().with("metadata", map(&[("f1d0", "2003c001")])),
        Props::new().with("keys", map(&[("f1d0", "generate")])),
        Props::new().with("version", Value::Str("v2".into())),
        Props::new().with("address", Value::Uint(0x80)),
    ] {
        assert!(Optiga::new(&props).is_err(), "{props:?}");
    }
}

#[test]
fn a_part_mid_session_round_trips_to_an_identical_chunk() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    assert!(h.handshake(&dev.platform_binding_secret()));
    h.apdu_with(0xf0, 0x00, &APPLICATION_ID, 0x23);
    // Something in every corner: a running hash, a session random, a counter
    // moved, metadata changed, and a response left unread in DATA.
    h.apdu_with(0xb0, 0xe2, &tlv(0x00, b"abc"), 0x23);
    let mut g = vec![0x00, 0x10, 0xe1, 0x01];
    g.extend_from_slice(&tlv(0x41, &[]));
    h.apdu_with(0x8c, 0x00, &g, 0x23);
    h.apdu_with(
        0x82,
        0x01,
        &[0xf1, 0xd3, 0x00, 0x00, 0x20, 0x03, 0xd1, 0x01, 0xff],
        0x23,
    );
    let a = [0x8c, 0x00, 0x00, 0x02, 0x00, 0x08];
    let payload = h.wrap(0x23, &a);
    let mut packet = vec![PCTR_PRESENCE];
    packet.extend_from_slice(&payload);
    h.send_packet(&packet);

    let bytes = save(&dev);
    let (other, bus2) = plain();
    restore(&other, &bytes);
    assert_eq!(save(&other), bytes, "an identical chunk");

    // Both finish the exchange the same way.
    let mut h2 = Host::new(&bus2);
    h2.tx_seq = h.tx_seq;
    h2.rx_seq = h.rx_seq;
    h2.presence = true;
    h2.session = h.session.as_ref().map(|s| HostSession {
        keys: s.keys,
        mseq: s.mseq,
        sseq: s.sseq,
    });
    let first = h.take_data();
    let second = h2.take_data();
    assert_eq!(first, second);
    let r = h2.unwrap(0x23, &second[1..]);
    assert_eq!(&r[..4], &[0x00, 0x00, 0x00, 0x08]);
    // And the hash context survived.
    let (sta, out) = h2.apdu_with(0xb0, 0xe2, &tlv(0x03, b"def"), 0x23);
    assert_eq!(sta, 0);
    assert_eq!(out, tlv(0x01, Sha256::digest(b"abcdef").as_ref()));
}

#[test]
fn a_reset_closes_the_application_and_keeps_the_store() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    assert_eq!(h.apdu(0x82, 0x00, &[0xf1, 0xd9, 0x00, 0x00, 0x99]).0, 0);
    dev.reset(ResetKind::Cold);
    let mut h = Host::new(&bus);
    assert_eq!(
        h.apdu(0x81, 0x00, &[0xf1, 0xd9]).0,
        0xff,
        "closed after reset"
    );
    h.open_application();
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd9]).1, [0x99], "NVM kept");
}

#[test]
fn a_debugger_peek_moves_nothing() {
    let (dev, bus) = plain();
    let h = Host::new(&bus);
    h.reg_write(reg::DATA_REG_LEN, &[]);
    assert_eq!(
        bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Read),
        Ack::Ack
    );
    let slave = dev.slave();
    assert_eq!(slave.peek(), 0x01);
    assert_eq!(slave.peek(), 0x01);
    assert_eq!(bus.read(Ack::Ack), 0x01);
    assert_eq!(slave.peek(), 0x15);
    assert_eq!(bus.read(Ack::Nack), 0x15);
    bus.stop();
}

// ---------------------------------------------------------------------------
// The reset pin and the supply (datasheet §5.1.4)
// ---------------------------------------------------------------------------

/// The driver every pin test uses.
const PIN_SOURCE: WireId = WireId(1);

fn pin(dev: &Optiga, name: &str) -> Arc<dyn WireSink> {
    dev.sink(name, &[PIN_SOURCE]).expect("the pin exists").sink
}

fn drive(p: &Arc<dyn WireSink>, high: bool) {
    p.set_level(PIN_SOURCE, 0, if high { Level::High } else { Level::Low });
}

/// Whether the part acknowledges its address.
fn acks(bus: &I2cBus) -> bool {
    let ack = bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Write);
    bus.stop();
    ack == Ack::Ack
}

/// What a host that has just reset the part does (issue #221): a fresh
/// master, `DATA_REG_LEN`, then `OpenApplication` as frame 0.
fn fresh_open(bus: &I2cBus) -> Host<'_> {
    let mut h = Host::new(bus);
    h.reg_write(reg::DATA_REG_LEN, &[0x01, 0x15]);
    let mut packet = vec![0x00, 0xf0, 0x00];
    packet.extend_from_slice(&(APPLICATION_ID.len() as u16).to_be_bytes());
    packet.extend_from_slice(&APPLICATION_ID);
    h.send_packet(&packet);
    h
}

#[test]
fn a_fresh_frame_zero_without_a_reset_is_a_repeat() {
    let (_dev, bus) = plain();
    Host::new(&bus).open_application();
    let h = fresh_open(&bus);
    // §3: not the next frame number, so the last ACK again and no answer.
    let f = h.read_frame();
    assert_eq!(f[0] & 0x80, 0x80, "a control frame, not the response");
    assert_eq!(f.len(), 5);
}

#[test]
fn a_reset_pulse_starts_a_fresh_link_with_the_application_closed() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    h.reg_write(reg::DATA_REG_LEN, &[0x00, 0x40]);
    let rst = pin(&dev, RST_PIN);
    drive(&rst, false);
    assert!(dev.held_in_reset());
    drive(&rst, true);
    assert!(!dev.held_in_reset());

    // Power-on state: DATA_REG_LEN back to its default, nothing waiting, the
    // application closed.
    let h = Host::new(&bus);
    assert_eq!(h.reg_read(reg::DATA_REG_LEN, 2), [0x01, 0x15]);
    assert_eq!(h.state(), (STATE_SOFT_RESET, 0));
    let mut h = Host::new(&bus);
    assert_eq!(h.apdu(0x81, 0x00, &[0xe0, 0xc2]).0, 0xff, "closed");

    // And the sequence of the issue, after another pulse, is answered.
    drive(&rst, false);
    drive(&rst, true);
    let mut h = fresh_open(&bus);
    let packet = h.take_data();
    assert_eq!(&packet[1..], &[0x00, 0x00, 0x00, 0x00], "OpenApplication");
}

#[test]
fn the_supply_is_a_power_cycle() {
    let (dev, bus) = plain();
    let mut h = Host::new(&bus);
    h.open_application();
    assert_eq!(h.apdu(0x82, 0x00, &[0xf1, 0xd9, 0x00, 0x00, 0x77]).0, 0);
    let vcc = pin(&dev, VCC_PIN);
    drive(&vcc, false);
    assert!(!acks(&bus), "no power, no ACK");
    drive(&vcc, true);
    let mut h = fresh_open(&bus);
    assert_eq!(h.take_data()[1], 0x00);
    assert_eq!(h.apdu(0x81, 0x00, &[0xf1, 0xd9]).1, [0x77], "NVM kept");
}

#[test]
fn a_part_held_in_reset_acknowledges_nothing() {
    let (dev, bus) = plain();
    assert!(acks(&bus));
    let rst = pin(&dev, RST_PIN);
    drive(&rst, false);
    assert!(!acks(&bus));
    assert_eq!(
        bus.start(Address::Seven(DEFAULT_ADDRESS), Direction::Read),
        Ack::Nack
    );
    bus.stop();
    // Both pins hold it; it comes back only when both let go.
    let vcc = pin(&dev, VCC_PIN);
    drive(&vcc, false);
    drive(&rst, true);
    assert!(!acks(&bus));
    drive(&vcc, true);
    assert!(acks(&bus), "no startup time asked for: answers at once");
}

#[test]
fn a_net_holding_the_reset_pins_weakly_still_reaches_them() {
    // A machine's nets hold every sink weakly (`core::device`). When `sink`
    // built the pin and kept nothing, the net's reference was dead before the
    // first edge and neither pin ever moved (#232).
    let (dev, bus) = plain();
    let net = |name| {
        let pin = dev.sink(name, &[PIN_SOURCE]).expect("the pin exists");
        Wire::builder()
            .source(PIN_SOURCE)
            .sink_weak(Arc::downgrade(&pin.sink), pin.line)
            .build()
    };
    let rst = net(RST_PIN);
    let vcc = net(VCC_PIN);
    // A net starts low and delivers only a change, so raise both first, as
    // the realize sweep does.
    rst.set(PIN_SOURCE, Level::High);
    vcc.set(PIN_SOURCE, Level::High);
    assert!(!dev.held_in_reset());
    rst.set(PIN_SOURCE, Level::Low);
    assert!(dev.held_in_reset());
    assert!(!acks(&bus));
    rst.set(PIN_SOURCE, Level::High);
    assert!(!dev.held_in_reset());
    vcc.set(PIN_SOURCE, Level::Low);
    assert!(dev.held_in_reset());
    vcc.set(PIN_SOURCE, Level::High);
    assert!(acks(&bus));
}

#[test]
fn startup_ticks_hold_off_the_first_transmission() {
    let (dev, bus) = build(
        Props::new()
            .with("seed", Value::Uint(7))
            .with("startup-ticks", Value::Uint(15_000)),
    );
    assert!(dev.is_lazy());
    // Power-on (§5.1.4.1).
    assert_eq!(dev.next_event_tick(), Some(15_000));
    assert!(!acks(&bus));
    dev.advance_to(14_999);
    assert!(!acks(&bus));
    dev.advance_to(15_000);
    assert_eq!(dev.next_event_tick(), None);
    assert!(acks(&bus));

    // A pulse at 20 000 (§5.1.4.2): tSTARTUP from the rising edge.
    dev.advance_to(20_000);
    let rst = pin(&dev, RST_PIN);
    drive(&rst, false);
    dev.advance_to(30_000);
    assert_eq!(dev.next_event_tick(), None, "nothing runs while held");
    drive(&rst, true);
    assert_eq!(dev.next_event_tick(), Some(45_000));
    dev.advance_to(44_999);
    assert!(!acks(&bus));
    dev.advance_to(45_000);
    Host::new(&bus).open_application();

    // A SOFT_RESET write imposes none.
    Host::new(&bus).reg_write(reg::SOFT_RESET, &[0x00, 0x00]);
    assert!(acks(&bus));
}

#[test]
fn reset_pins_round_trip_through_a_snapshot() {
    let props = || {
        Props::new()
            .with("seed", Value::Uint(7))
            .with("startup-ticks", Value::Uint(100))
    };
    let (dev, bus) = build(props());
    dev.advance_to(100);
    Host::new(&bus).open_application();
    let vcc = pin(&dev, VCC_PIN);
    drive(&vcc, false);
    dev.advance_to(250);

    // Held in reset.
    let bytes = save(&dev);
    let (other, bus2) = build(props());
    restore(&other, &bytes);
    assert_eq!(save(&other), bytes, "an identical chunk");
    assert!(other.held_in_reset());
    assert_eq!(other.ticks(), 250);
    assert!(!acks(&bus2));

    // Mid-startup.
    drive(&vcc, true);
    let bytes = save(&dev);
    let (other, bus2) = build(props());
    restore(&other, &bytes);
    assert_eq!(save(&other), bytes, "an identical chunk");
    assert!(!other.held_in_reset());
    assert_eq!(other.next_event_tick(), Some(350));
    assert!(!acks(&bus2));
    other.advance_to(350);
    let mut h = fresh_open(&bus2);
    assert_eq!(h.take_data()[1], 0x00, "a fresh link after the snapshot");
}

#[test]
fn a_v1_chunk_migrates_to_a_part_out_of_reset() {
    let (dev, bus) = plain();
    Host::new(&bus).open_application();
    let v2 = save(&dev);
    let payload = {
        let reader = StateReader::new(&v2).unwrap();
        let chunk = reader
            .load(
                "optiga",
                OPTIGA_CLASS.name,
                OPTIGA_CLASS.version,
                &Migrations::new(),
            )
            .unwrap();
        // v1 is v2 without its last two bools and two u64s.
        let data = chunk.data();
        data[..data.len() - 18].to_vec()
    };
    let mut shape = MachineShape::new();
    shape.add_device("optiga", OPTIGA_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    w.chunk("optiga", OPTIGA_CLASS.name, 1)
        .unwrap()
        .write_all(&payload)
        .unwrap();
    let v1 = w.to_vec().unwrap();

    let mut migrations = Migrations::new();
    super::migrations(&mut migrations).unwrap();
    let (other, bus2) = plain();
    let reader = StateReader::new(&v1).unwrap();
    let chunk = reader
        .load(
            "optiga",
            OPTIGA_CLASS.name,
            OPTIGA_CLASS.version,
            &migrations,
        )
        .unwrap();
    other.load(&mut chunk.reader()).unwrap();
    assert_eq!(save(&other), v2, "the same part as v2 saved it");
    assert!(!other.held_in_reset());
    assert!(acks(&bus2));
}
