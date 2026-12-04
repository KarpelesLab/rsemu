//! Tests for the TROPIC01 model.
//!
//! The host side here is written separately from the part, straight from the
//! datasheet's Figure 15 and Figure 13, using `purecrypto`'s primitives rather
//! than the module's own `hkdf`/`session_keys`/`handshake_hash` — a part and a
//! host that shared one wrong derivation would agree with each other and with
//! nothing else.

use super::*;

use alloc::vec;
use alloc::vec::Vec;

use purecrypto::ec::Ed25519PublicKey;
use purecrypto::ec::ecdsa::EcdsaPublicKey;
use purecrypto::ec::ecdsa::Signature;
use purecrypto::ec::ed25519::Ed25519Signature;

use crate::bus::spi::SpiBus;
use crate::core::entropy::EntropyMeter;
use crate::core::props::{Media, Value};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

/// The host's pairing private key for slot 0.
const SH0_PRIV: [u8; 32] = [0x11; 32];
/// A second host key, for slot 1.
const SH1_PRIV: [u8; 32] = [0x22; 32];

fn pubkey(private: [u8; 32]) -> [u8; 32] {
    X25519PrivateKey::from_bytes(private).public_key()
}

fn hex(bytes: &[u8]) -> String {
    let mut s = String::new();
    for b in bytes {
        s.push_str(&alloc::format!("{b:02x}"));
    }
    s
}

/// A part with `props` on its own bus, chip select 0, realized at `tropic`.
fn build(props: Props) -> (Tropic01, Arc<SpiBus>) {
    let dev = Tropic01::new(&props).expect("it builds");
    dev.seed_from_path("tropic");
    let bus = Arc::new(SpiBus::new());
    bus.attach(ChipSelect(0), dev.slave())
        .expect("room on the bus");
    (dev, bus)
}

/// The standard fixture: SH0PUB in slot 0 and SH1PUB in slot 1.
fn provisioned() -> (Tropic01, Arc<SpiBus>) {
    build(
        Props::new()
            .with("seed", Value::Uint(7))
            .with("pairing-key-0", Value::Str(hex(&pubkey(SH0_PRIV))))
            .with("pairing-key-1", Value::Str(hex(&pubkey(SH1_PRIV)))),
    )
}

// ---------------------------------------------------------------------------
// L1/L2, as a host drives them
// ---------------------------------------------------------------------------

/// One chip-select frame: every byte out, every byte back.
fn frame(bus: &SpiBus, bytes: &[u8]) -> Vec<u8> {
    bus.select(Some(ChipSelect(0)));
    let back = bytes
        .iter()
        .map(|&b| bus.transfer(u32::from(b)) as u8)
        .collect();
    bus.select(None);
    back
}

/// A `Get_Response` frame, read the way DS Figure 7 says: STATUS, and only if
/// it is not NO_RESP, the length, data and CRC. Returns the CHIP_STATUS byte
/// too, and checks the CRC.
fn get_response(bus: &SpiBus) -> (u8, u8, Vec<u8>) {
    bus.select(Some(ChipSelect(0)));
    let chip = bus.transfer(u32::from(GET_RESPONSE)) as u8;
    let status = bus.transfer(0) as u8;
    if status == STATUS_NO_RESP {
        bus.select(None);
        return (chip, status, Vec::new());
    }
    let len = bus.transfer(0) as u8;
    let data: Vec<u8> = (0..len).map(|_| bus.transfer(0) as u8).collect();
    let crc = [bus.transfer(0) as u8, bus.transfer(0) as u8];
    bus.select(None);
    let mut covered = vec![status, len];
    covered.extend_from_slice(&data);
    assert_eq!(
        crc,
        crc16(&covered),
        "RSP_CRC covers STATUS, RSP_LEN, RSP_DATA"
    );
    (chip, status, data)
}

/// Send a request, read its response.
fn l2(bus: &SpiBus, req_id: u8, data: &[u8]) -> (u8, Vec<u8>) {
    frame(bus, &request(req_id, data));
    let (_, status, data) = get_response(bus);
    (status, data)
}

// ---------------------------------------------------------------------------
// The host's half of the secure channel, from DS Figure 15
// ---------------------------------------------------------------------------

fn host_hkdf(ck: &[u8], input: &[u8]) -> ([u8; 32], [u8; 32]) {
    let tmp = HmacSha256::mac(ck, input);
    let o1 = HmacSha256::mac(&tmp, &[1]);
    let mut m = o1.to_vec();
    m.push(2);
    (o1, HmacSha256::mac(&tmp, &m))
}

fn host_sha(parts: &[&[u8]]) -> [u8; 32] {
    let mut h = Sha256::new();
    for p in parts {
        h.update(p);
    }
    h.finalize()
}

/// A host's view of an open session.
struct Host {
    kcmd: [u8; 32],
    kres: [u8; 32],
    n: u32,
}

/// Why a handshake did not give the host a session.
#[derive(Debug, PartialEq, Eq)]
enum HandshakeError {
    /// The part refused, with this L2 status.
    Status(u8),
    /// The part answered, and its tag did not verify: the host does not hold
    /// the private key for the slot it named, or is talking to another part.
    Tag,
}

fn handshake(
    bus: &SpiBus,
    sh_priv: [u8; 32],
    pkey: u8,
    st_pub: [u8; 32],
) -> core::result::Result<Host, HandshakeError> {
    let eh = X25519PrivateKey::from_bytes([0x5a ^ pkey; 32]);
    let ehpub = eh.public_key();
    let mut req = ehpub.to_vec();
    req.push(pkey);
    let (status, data) = l2(bus, REQ_HANDSHAKE, &req);
    if status != STATUS_REQ_OK {
        return Err(HandshakeError::Status(status));
    }
    assert_eq!(data.len(), 48, "E_TPUB || T_TAUTH (API Table 8)");
    let mut etpub = [0u8; 32];
    etpub.copy_from_slice(&data[..32]);
    let mut tag = [0u8; 16];
    tag.copy_from_slice(&data[32..]);
    let shipub = pubkey(sh_priv);
    let name = b"Noise_KK1_25519_AESGCM_SHA256\0\0\0";
    let h = host_sha(&[name]);
    let h = host_sha(&[&h, &shipub]);
    let h = host_sha(&[&h, &st_pub]);
    let h = host_sha(&[&h, &ehpub]);
    let h = host_sha(&[&h, &[pkey]]);
    let h = host_sha(&[&h, &etpub]);
    let shi = X25519PrivateKey::from_bytes(sh_priv);
    let (ck, _) = host_hkdf(name, &eh.diffie_hellman(&etpub).unwrap());
    let (ck, _) = host_hkdf(&ck, &shi.diffie_hellman(&etpub).unwrap());
    let (ck, kauth) = host_hkdf(&ck, &eh.diffie_hellman(&st_pub).unwrap());
    let (kcmd, kres) = host_hkdf(&ck, &[]);
    let host = Host { kcmd, kres, n: 0 };
    match Gcm::new(Aes256::new(&kauth)).decrypt(&[0u8; 12], &h, &mut [], &tag) {
        Ok(()) => Ok(host),
        Err(_) => Err(HandshakeError::Tag),
    }
}

/// Why an L3 command did not produce a result.
#[derive(Debug, PartialEq, Eq)]
enum L3Error {
    /// An L2 status other than the expected one.
    Status(u8),
    /// The result's tag did not verify.
    Tag,
}

impl Host {
    /// Encrypt, split, send, collect and decrypt one L3 command (DS Figure 13
    /// and §7.3.7). Returns `RESULT || RES_DATA`.
    fn l3(&mut self, bus: &SpiBus, cmd: u8, data: &[u8]) -> core::result::Result<Vec<u8>, L3Error> {
        let mut body = vec![cmd];
        body.extend_from_slice(data);
        let iv = l3_iv(self.n);
        let tag = Gcm::new(Aes256::new(&self.kcmd)).encrypt(&iv, &[], &mut body);
        let mut packet = (body.len() as u16).to_le_bytes().to_vec();
        packet.extend_from_slice(&body);
        packet.extend_from_slice(&tag);
        let chunks: Vec<&[u8]> = packet.chunks(MAX_L2_DATA).collect();
        for (i, chunk) in chunks.iter().enumerate() {
            let (status, _) = l2(bus, REQ_ENCRYPTED_CMD, chunk);
            let want = if i + 1 == chunks.len() {
                STATUS_REQ_OK
            } else {
                STATUS_REQ_CONT
            };
            if status != want {
                return Err(L3Error::Status(status));
            }
        }
        let mut result = Vec::new();
        loop {
            let (_, status, piece) = get_response(bus);
            match status {
                STATUS_RES_CONT => {
                    assert!(piece.len() <= RESULT_CHUNK, "DS §7.3.7: up to 128 bytes");
                    result.extend_from_slice(&piece);
                }
                STATUS_RES_OK => {
                    result.extend_from_slice(&piece);
                    break;
                }
                other => return Err(L3Error::Status(other)),
            }
        }
        let size = usize::from(u16::from_le_bytes([result[0], result[1]]));
        assert_eq!(
            result.len(),
            2 + size + 16,
            "RES_SIZE | RES_CIPHERTEXT | RES_TAG"
        );
        let mut plain = result[2..2 + size].to_vec();
        let mut tag = [0u8; 16];
        tag.copy_from_slice(&result[2 + size..]);
        Gcm::new(Aes256::new(&self.kres))
            .decrypt(&iv, &[], &mut plain, &tag)
            .map_err(|_| L3Error::Tag)?;
        self.n += 1;
        Ok(plain)
    }
}

fn session(dev: &Tropic01, bus: &SpiBus) -> Host {
    handshake(bus, SH0_PRIV, 0, dev.st_pub()).expect("slot 0 holds SH0PUB")
}

fn slot_arg(slot: u16) -> Vec<u8> {
    slot.to_le_bytes().to_vec()
}

// ---------------------------------------------------------------------------
// L1 and L2
// ---------------------------------------------------------------------------

#[test]
fn crc16_is_the_unreflected_0x8005_crc_sent_low_byte_first() {
    // CRC-16 with polynomial 0x8005, initial value 0 and no reflection is the
    // catalogued CRC-16/UMTS (also BUYPASS), whose check value over
    // "123456789" is 0xFEE8.
    assert_eq!(crc16(b"123456789"), [0xe8, 0xfe]);
}

#[test]
fn the_first_byte_of_every_frame_is_chip_status() {
    let (_, bus) = provisioned();
    let back = frame(&bus, &request(REQ_GET_INFO, &[INFO_RISCV_FW, 0]));
    assert_eq!(back[0], CHIP_READY, "DS Table 7, and nothing else is set");
    assert!(
        back[1..].iter().all(|&b| b == 0xff),
        "SDO floats during a request"
    );
}

#[test]
fn get_response_with_nothing_pending_is_no_resp_to_the_end_of_the_frame() {
    let (_, bus) = provisioned();
    let back = frame(&bus, &[GET_RESPONSE, 0, 0, 0, 0]);
    assert_eq!(back, [CHIP_READY, 0xff, 0xff, 0xff, 0xff]);
}

#[test]
fn a_frame_with_a_bad_crc_gets_crc_err_and_is_ignored() {
    let (_, bus) = provisioned();
    let mut bad = request(REQ_GET_INFO, &[INFO_RISCV_FW, 0]);
    let last = bad.len() - 1;
    bad[last] ^= 0x01;
    frame(&bus, &bad);
    let (_, status, data) = get_response(&bus);
    assert_eq!(status, STATUS_CRC_ERR);
    assert!(data.is_empty());
    // An impossible REQ_LEN is the same answer (DS §7.3.7).
    frame(&bus, &[REQ_GET_INFO, 253, 0, 0]);
    assert_eq!(get_response(&bus).1, STATUS_CRC_ERR);
    // And the host repeating itself works.
    assert_eq!(
        l2(&bus, REQ_GET_INFO, &[INFO_RISCV_FW, 0]),
        (STATUS_REQ_OK, FW_VERSION.to_vec())
    );
}

#[test]
fn resend_req_repeats_the_last_response() {
    let (_, bus) = provisioned();
    let first = l2(&bus, REQ_GET_INFO, &[INFO_CHIP_ID, 0]);
    assert_eq!(first.0, STATUS_REQ_OK);
    assert_eq!(l2(&bus, REQ_RESEND, &[]), first);
    // A response is read once; the next Get_Response has nothing.
    assert_eq!(get_response(&bus).1, STATUS_NO_RESP);
}

#[test]
fn unknown_requests_are_unknown() {
    let (_, bus) = provisioned();
    assert_eq!(l2(&bus, 0x55, &[]).0, STATUS_UNKNOWN_REQ);
    assert_eq!(l2(&bus, REQ_GET_LOG, &[]).0, STATUS_RESP_DISABLED);
}

#[test]
fn the_certificate_store_carries_st_pub_under_the_x25519_oid() {
    let (dev, bus) = provisioned();
    let mut store = Vec::new();
    for block in 0..(CERT_STORE_BYTES / INFO_BLOCK) as u8 {
        let (status, data) = l2(&bus, REQ_GET_INFO, &[INFO_X509, block]);
        assert_eq!(status, STATUS_REQ_OK);
        assert_eq!(data.len(), INFO_BLOCK);
        store.extend_from_slice(&data);
    }
    assert_eq!(&store[..2], &[1, 4], "version 1, four certificates");
    let device_len = usize::from(u16::from_be_bytes([store[2], store[3]]));
    let device = &store[10..10 + device_len];
    assert_eq!(device[0], 0x30, "a DER SEQUENCE");
    // The SPKI: OID 1.3.101.110, then a BIT STRING of 33 bytes with no unused
    // bits and the key.
    let at = device
        .windows(3)
        .position(|w| w == [0x2b, 0x65, 0x6e])
        .expect("the X25519 OID");
    assert_eq!(&device[at + 3..at + 6], &[0x03, 0x21, 0x00]);
    assert_eq!(&device[at + 6..at + 38], &dev.st_pub());
    // Past the last block there is no block.
    assert_eq!(l2(&bus, REQ_GET_INFO, &[INFO_X509, 30]).0, STATUS_GEN_ERR);
}

#[test]
fn chip_id_is_128_bytes_with_a_seeded_serial() {
    let (_, bus) = provisioned();
    let (status, id) = l2(&bus, REQ_GET_INFO, &[INFO_CHIP_ID, 0]);
    assert_eq!(status, STATUS_REQ_OK);
    assert_eq!(id.len(), 128);
    assert_eq!(&id[28..32], b"ACAB");
    let (other, bus2) = build(Props::new().with("seed", Value::Uint(8)));
    let _ = other;
    let (_, id2) = l2(&bus2, REQ_GET_INFO, &[INFO_CHIP_ID, 0]);
    assert_ne!(
        id[52..68],
        id2[52..68],
        "a different seed, a different serial"
    );
}

// ---------------------------------------------------------------------------
// The secure channel
// ---------------------------------------------------------------------------

#[test]
fn a_handshake_on_a_provisioned_slot_opens_a_session() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    assert!(dev.in_session());
    let out = host.l3(&bus, CMD_PING, b"hello").unwrap();
    assert_eq!(out[0], RESULT_OK);
    assert_eq!(&out[1..], b"hello");
    // The nonce moved on both sides: a second command still decrypts.
    let out = host.l3(&bus, CMD_PING, b"again").unwrap();
    assert_eq!(&out[1..], b"again");
}

#[test]
fn a_handshake_on_a_blank_slot_is_hsk_err() {
    let (dev, bus) = provisioned();
    assert_eq!(
        handshake(&bus, SH0_PRIV, 2, dev.st_pub()).err(),
        Some(HandshakeError::Status(STATUS_HSK_ERR))
    );
    assert_eq!(
        handshake(&bus, SH0_PRIV, 4, dev.st_pub()).err(),
        Some(HandshakeError::Status(STATUS_HSK_ERR))
    );
    assert!(!dev.in_session());
}

#[test]
fn a_session_with_an_unknown_pairing_key_fails_at_the_handshake() {
    let (dev, bus) = provisioned();
    // The host names slot 0 but holds a key the part has never seen. The part
    // cannot tell (it only knows SH0PUB), so it answers — and the tag it
    // computes over its half of the key schedule does not verify on the
    // host's half.
    let stranger = [0x33; 32];
    assert_eq!(
        handshake(&bus, stranger, 0, dev.st_pub()).err(),
        Some(HandshakeError::Tag)
    );
    // A host that carried on regardless — with keys that are not the part's —
    // is refused at its first command, and the session is gone (DS Table 11,
    // TAG_ERR).
    let mut wrong = Host {
        kcmd: [0; 32],
        kres: [0; 32],
        n: 0,
    };
    assert!(dev.in_session(), "the part thinks the handshake went fine");
    assert_eq!(
        wrong.l3(&bus, CMD_PING, b"x").err(),
        Some(L3Error::Status(STATUS_TAG_ERR))
    );
    assert!(!dev.in_session());
    // And a handshake against the wrong ST_PUB fails the same way.
    assert_eq!(
        handshake(&bus, SH0_PRIV, 0, pubkey([0x44; 32])).err(),
        Some(HandshakeError::Tag)
    );
}

#[test]
fn encrypted_commands_need_a_session() {
    let (_, bus) = provisioned();
    assert_eq!(l2(&bus, REQ_ENCRYPTED_CMD, &[1, 0, 0]).0, STATUS_NO_SESSION);
}

#[test]
fn a_long_ping_is_split_both_ways() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    let message: Vec<u8> = (0..4096u32).map(|i| (i * 7) as u8).collect();
    let out = host.l3(&bus, CMD_PING, &message).unwrap();
    assert_eq!(&out[1..], &message[..]);
}

#[test]
fn a_chunk_with_a_bad_crc_is_resent_alone() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    // Build a two-chunk command by hand and corrupt the second chunk once.
    let message = vec![0xa5u8; 300];
    let mut body = vec![CMD_PING];
    body.extend_from_slice(&message);
    let iv = l3_iv(host.n);
    let tag = Gcm::new(Aes256::new(&host.kcmd)).encrypt(&iv, &[], &mut body);
    let mut packet = (body.len() as u16).to_le_bytes().to_vec();
    packet.extend_from_slice(&body);
    packet.extend_from_slice(&tag);
    let (a, b) = packet.split_at(MAX_L2_DATA);
    assert_eq!(l2(&bus, REQ_ENCRYPTED_CMD, a).0, STATUS_REQ_CONT);
    let mut bad = request(REQ_ENCRYPTED_CMD, b);
    bad[3] ^= 0xff;
    frame(&bus, &bad);
    assert_eq!(get_response(&bus).1, STATUS_CRC_ERR);
    // DS §7.3.7 Note: resend only the last chunk.
    assert_eq!(l2(&bus, REQ_ENCRYPTED_CMD, b).0, STATUS_REQ_OK);
    let mut result = Vec::new();
    loop {
        let (_, status, piece) = get_response(&bus);
        result.extend_from_slice(&piece);
        if status == STATUS_RES_OK {
            break;
        }
        assert_eq!(status, STATUS_RES_CONT);
    }
    let size = usize::from(u16::from_le_bytes([result[0], result[1]]));
    let mut plain = result[2..2 + size].to_vec();
    let mut tag = [0u8; 16];
    tag.copy_from_slice(&result[2 + size..]);
    Gcm::new(Aes256::new(&host.kres))
        .decrypt(&iv, &[], &mut plain, &tag)
        .unwrap();
    assert_eq!(&plain[1..], &message[..]);
    host.n += 1;
    assert_eq!(host.l3(&bus, CMD_PING, b"").unwrap(), vec![RESULT_OK]);
}

#[test]
fn session_abort_and_sleep_end_the_session() {
    let (dev, bus) = provisioned();
    let _ = session(&dev, &bus);
    assert_eq!(l2(&bus, REQ_SESSION_ABORT, &[]).0, STATUS_REQ_OK);
    assert!(!dev.in_session());
    let _ = session(&dev, &bus);
    assert_eq!(l2(&bus, REQ_SLEEP, &[SLEEP_MODE]).0, STATUS_REQ_OK);
    assert!(!dev.in_session());
    // Any request wakes it (DS §6.4).
    assert_eq!(l2(&bus, REQ_GET_INFO, &[INFO_RISCV_FW, 0]).0, STATUS_REQ_OK);
}

#[test]
fn a_maintenance_reboot_lands_in_start_up_mode_after_the_response_is_read() {
    let (dev, bus) = provisioned();
    let _ = session(&dev, &bus);
    frame(&bus, &request(REQ_STARTUP, &[STARTUP_MAINTENANCE]));
    let (chip, status, _) = get_response(&bus);
    assert_eq!((chip, status), (CHIP_READY, STATUS_REQ_OK));
    // Now it has restarted.
    assert!(!dev.in_session());
    assert_eq!(frame(&bus, &[GET_RESPONSE])[0], CHIP_READY | CHIP_START);
    assert_eq!(
        handshake(&bus, SH0_PRIV, 0, dev.st_pub()).err(),
        Some(HandshakeError::Status(STATUS_UNKNOWN_REQ)),
        "DS §6.6: no handshake in Start-up mode"
    );
    assert_eq!(l2(&bus, REQ_STARTUP, &[STARTUP_REBOOT]).0, STATUS_REQ_OK);
    assert_eq!(frame(&bus, &[GET_RESPONSE])[0], CHIP_READY);
    let _ = session(&dev, &bus);
}

// ---------------------------------------------------------------------------
// L3 commands
// ---------------------------------------------------------------------------

#[test]
fn pairing_keys_write_read_and_invalidate() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    assert_eq!(
        host.l3(&bus, CMD_PAIRING_KEY_READ, &slot_arg(2)).unwrap(),
        vec![RESULT_SLOT_EMPTY]
    );
    let key = pubkey([0x77; 32]);
    let mut write = slot_arg(2);
    write.push(0);
    write.extend_from_slice(&key);
    assert_eq!(
        host.l3(&bus, CMD_PAIRING_KEY_WRITE, &write).unwrap(),
        vec![RESULT_OK]
    );
    // Only a blank slot takes a key.
    assert_eq!(
        host.l3(&bus, CMD_PAIRING_KEY_WRITE, &write).unwrap(),
        vec![RESULT_FAIL]
    );
    let read = host.l3(&bus, CMD_PAIRING_KEY_READ, &slot_arg(2)).unwrap();
    assert_eq!(read[0], RESULT_OK);
    assert_eq!(&read[4..], &key);
    assert_eq!(
        host.l3(&bus, CMD_PAIRING_KEY_INVALIDATE, &slot_arg(2))
            .unwrap(),
        vec![RESULT_OK]
    );
    assert_eq!(
        host.l3(&bus, CMD_PAIRING_KEY_READ, &slot_arg(2)).unwrap(),
        vec![RESULT_SLOT_INVALID]
    );
    // And an invalidated slot opens no session.
    assert_eq!(
        handshake(&bus, [0x77; 32], 2, dev.st_pub()).err(),
        Some(HandshakeError::Status(STATUS_HSK_ERR))
    );
}

#[test]
fn user_access_privileges_follow_the_session_slot() {
    // R-Config: CFG_UAP_PING = 0x01, Ping only from pairing slot 0 (the
    // datasheet's own example, DS §7.5.2).
    let mut r_config = vec![0xffu8; CONFIG_WORDS * 4];
    r_config[0x100..0x104].copy_from_slice(&1u32.to_le_bytes());
    let (dev, bus) = build(
        Props::new()
            .with("pairing-key-0", Value::Str(hex(&pubkey(SH0_PRIV))))
            .with("pairing-key-1", Value::Str(hex(&pubkey(SH1_PRIV))))
            .with("r-config", Value::Media(Media::new("r-config", r_config))),
    );
    let mut host = session(&dev, &bus);
    assert_eq!(host.l3(&bus, CMD_PING, b"a").unwrap()[0], RESULT_OK);
    let mut other = handshake(&bus, SH1_PRIV, 1, dev.st_pub()).unwrap();
    assert_eq!(
        other.l3(&bus, CMD_PING, b"a").unwrap(),
        vec![RESULT_UNAUTHORIZED]
    );
    // UNAUTHORIZED is a valid result: the session carries on.
    assert!(dev.in_session());
    let read = other.l3(&bus, CMD_R_CONFIG_READ, &[0x00, 0x01]).unwrap();
    assert_eq!(&read[4..], &1u32.to_le_bytes());
}

#[test]
fn configuration_writes_only_clear_bits_and_erase_sets_them() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    let mut write = vec![0x20, 0x01, 0];
    write.extend_from_slice(&0x0000_00f0u32.to_le_bytes());
    assert_eq!(
        host.l3(&bus, CMD_R_CONFIG_WRITE, &write).unwrap(),
        vec![RESULT_OK]
    );
    let mut write = vec![0x20, 0x01, 0];
    write.extend_from_slice(&0x0000_0f0fu32.to_le_bytes());
    host.l3(&bus, CMD_R_CONFIG_WRITE, &write).unwrap();
    let read = host.l3(&bus, CMD_R_CONFIG_READ, &[0x20, 0x01]).unwrap();
    assert_eq!(&read[4..], &0u32.to_le_bytes());
    assert_eq!(
        host.l3(&bus, CMD_R_CONFIG_ERASE, &[]).unwrap(),
        vec![RESULT_OK]
    );
    let read = host.l3(&bus, CMD_R_CONFIG_READ, &[0x20, 0x01]).unwrap();
    assert_eq!(&read[4..], &u32::MAX.to_le_bytes());
    // I-Config: one bit at a time, for ever.
    assert_eq!(
        host.l3(&bus, CMD_I_CONFIG_WRITE, &[0x00, 0x01, 5]).unwrap(),
        vec![RESULT_OK]
    );
    let read = host.l3(&bus, CMD_I_CONFIG_READ, &[0x00, 0x01]).unwrap();
    assert_eq!(&read[4..], &(!(1u32 << 5)).to_le_bytes());
}

#[test]
fn user_data_must_be_erased_before_it_is_written_again() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    let mut write = slot_arg(300);
    write.push(0);
    write.extend_from_slice(&[0x42; UDATA_BYTES]);
    assert_eq!(
        host.l3(&bus, CMD_R_MEM_WRITE, &write).unwrap(),
        vec![RESULT_OK]
    );
    assert_eq!(
        host.l3(&bus, CMD_R_MEM_WRITE, &write).unwrap(),
        vec![RESULT_SLOT_NOT_EMPTY]
    );
    let read = host.l3(&bus, CMD_R_MEM_READ, &slot_arg(300)).unwrap();
    assert_eq!(&read[4..], &[0x42; UDATA_BYTES][..]);
    assert_eq!(
        host.l3(&bus, CMD_R_MEM_ERASE, &slot_arg(300)).unwrap(),
        vec![RESULT_OK]
    );
    assert_eq!(
        host.l3(&bus, CMD_R_MEM_READ, &slot_arg(300)).unwrap(),
        vec![RESULT_FAIL],
        "DS §7.6: reading an erased slot is FAIL"
    );
    assert_eq!(
        host.l3(&bus, CMD_R_MEM_READ, &slot_arg(512)).unwrap(),
        vec![RESULT_FAIL]
    );
}

#[test]
fn monotonic_counters_count_down_to_zero_and_stop() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    assert_eq!(
        host.l3(&bus, CMD_MCOUNTER_GET, &slot_arg(1)).unwrap(),
        vec![RESULT_COUNTER_INVALID]
    );
    let mut init = slot_arg(1);
    init.push(0);
    init.extend_from_slice(&2u32.to_le_bytes());
    assert_eq!(
        host.l3(&bus, CMD_MCOUNTER_INIT, &init).unwrap(),
        vec![RESULT_OK]
    );
    // DS Figure 21, step by step.
    assert_eq!(
        host.l3(&bus, CMD_MCOUNTER_UPDATE, &slot_arg(1)).unwrap(),
        vec![RESULT_OK]
    );
    assert_eq!(
        host.l3(&bus, CMD_MCOUNTER_UPDATE, &slot_arg(1)).unwrap(),
        vec![RESULT_OK]
    );
    assert_eq!(
        host.l3(&bus, CMD_MCOUNTER_UPDATE, &slot_arg(1)).unwrap(),
        vec![RESULT_UPDATE_ERR]
    );
    let get = host.l3(&bus, CMD_MCOUNTER_GET, &slot_arg(1)).unwrap();
    assert_eq!(get, [RESULT_OK, 0, 0, 0, 0, 0, 0, 0]);
}

#[test]
fn random_value_get_is_deterministic_per_seed() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    let a = host.l3(&bus, CMD_RANDOM, &[255]).unwrap();
    assert_eq!(a.len(), 4 + 255);
    let (dev2, bus2) = provisioned();
    let mut host2 = session(&dev2, &bus2);
    assert_eq!(host2.l3(&bus2, CMD_RANDOM, &[255]).unwrap(), a);
    let b = host.l3(&bus, CMD_RANDOM, &[255]).unwrap();
    assert_ne!(a, b, "the stream moves on");
}

#[test]
fn the_entropy_meter_counts_both_trngs() {
    let (dev, bus) = provisioned();
    let meter = Device::export(&dev, ExportId::ENTROPY_METER)
        .and_then(|e| EntropyMeter::from_export(&e))
        .expect("the part publishes a meter");
    assert!(Arc::ptr_eq(&meter, &dev.entropy_meter()));
    assert_eq!(meter.draws(), 0, "nothing before a host asks");

    // The handshake's ephemeral key stays inside.
    let mut host = session(&dev, &bus);
    assert_eq!(
        (meter.draws(), meter.delivered(), meter.internal()),
        (1, 0, 32)
    );

    // Random_Value_Get hands its bytes over; zero bytes draws nothing.
    host.l3(&bus, CMD_RANDOM, &[16]).unwrap();
    host.l3(&bus, CMD_RANDOM, &[0]).unwrap();
    assert_eq!(
        (meter.draws(), meter.delivered(), meter.internal()),
        (2, 16, 32)
    );

    // A generated key is internal; signing with it draws nothing.
    let mut gen_cmd = slot_arg(3);
    gen_cmd.push(CURVE_P256);
    assert_eq!(
        host.l3(&bus, CMD_ECC_GENERATE, &gen_cmd).unwrap(),
        vec![RESULT_OK]
    );
    let mut sign = slot_arg(3);
    sign.extend_from_slice(&[0; 13]);
    sign.extend_from_slice(&[0x5a; 32]);
    assert_eq!(host.l3(&bus, CMD_ECDSA_SIGN, &sign).unwrap()[0], RESULT_OK);
    assert_eq!(
        (meter.draws(), meter.delivered(), meter.internal()),
        (3, 16, 64)
    );
}

#[test]
fn ecdsa_sign_verifies_on_p256_for_a_generated_and_a_stored_key() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    let mut gen_cmd = slot_arg(3);
    gen_cmd.push(CURVE_P256);
    assert_eq!(
        host.l3(&bus, CMD_ECC_GENERATE, &gen_cmd).unwrap(),
        vec![RESULT_OK]
    );
    assert_eq!(
        host.l3(&bus, CMD_ECC_GENERATE, &gen_cmd).unwrap(),
        vec![RESULT_FAIL],
        "DS §7.7.1: the slot is taken"
    );
    // A known scalar, so the public key can be checked independently.
    let d = [0x01u8; 32];
    let mut store = slot_arg(9);
    store.push(CURVE_P256);
    store.extend_from_slice(&[0; 12]);
    store.extend_from_slice(&d);
    assert_eq!(
        host.l3(&bus, CMD_ECC_STORE, &store).unwrap(),
        vec![RESULT_OK]
    );

    for (slot, origin) in [(3u16, ORIGIN_GENERATED), (9, ORIGIN_STORED)] {
        let read = host.l3(&bus, CMD_ECC_READ, &slot_arg(slot)).unwrap();
        assert_eq!(read.len(), 80, "API Table 30: RES_SIZE 0x50 for P-256");
        assert_eq!((read[1], read[2]), (CURVE_P256, origin));
        let mut sec1 = vec![0x04];
        sec1.extend_from_slice(&read[16..80]);
        let public = EcdsaPublicKey::from_sec1(&sec1).expect("a point on P-256");
        if slot == 9 {
            assert_eq!(
                public.to_sec1(),
                EcdsaPrivateKey::from_bytes(&d)
                    .unwrap()
                    .public_key()
                    .to_sec1()
            );
        }
        let digest = Sha256::digest(b"a message the host hashed itself");
        let mut sign = slot_arg(slot);
        sign.extend_from_slice(&[0; 13]);
        sign.extend_from_slice(&digest);
        let sig = host.l3(&bus, CMD_ECDSA_SIGN, &sign).unwrap();
        assert_eq!(sig.len(), 80);
        assert_eq!(sig[0], RESULT_OK);
        let mut rs = [0u8; 64];
        rs.copy_from_slice(&sig[16..80]);
        public
            .verify_prehash(&digest, &Signature::from_bytes(&rs))
            .expect("the signature verifies");
    }
    // An Ed25519 slot, or an empty one, is not an ECDSA key.
    let mut sign = slot_arg(4);
    sign.extend_from_slice(&[0; 45]);
    assert_eq!(
        host.l3(&bus, CMD_ECDSA_SIGN, &sign).unwrap(),
        vec![RESULT_INVALID_KEY]
    );
    // A P-256 scalar of zero is refused at store time.
    let mut zero = slot_arg(10);
    zero.push(CURVE_P256);
    zero.extend_from_slice(&[0; 44]);
    assert_eq!(
        host.l3(&bus, CMD_ECC_STORE, &zero).unwrap(),
        vec![RESULT_FAIL]
    );
    assert_eq!(
        host.l3(&bus, CMD_ECC_ERASE, &slot_arg(3)).unwrap(),
        vec![RESULT_OK]
    );
    assert_eq!(
        host.l3(&bus, CMD_ECC_READ, &slot_arg(3)).unwrap(),
        vec![RESULT_INVALID_KEY]
    );
}

#[test]
fn eddsa_sign_verifies_on_ed25519_for_a_generated_and_a_stored_key() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    let mut gen_cmd = slot_arg(5);
    gen_cmd.push(CURVE_ED25519);
    assert_eq!(
        host.l3(&bus, CMD_ECC_GENERATE, &gen_cmd).unwrap(),
        vec![RESULT_OK]
    );
    // RFC 8032 §7.1 TEST 1's secret key, so the public key is a published
    // vector rather than something this file computed.
    let seed: [u8; 32] = [
        0x9d, 0x61, 0xb1, 0x9d, 0xef, 0xfd, 0x5a, 0x60, 0xba, 0x84, 0x4a, 0xf4, 0x92, 0xec, 0x2c,
        0xc4, 0x44, 0x49, 0xc5, 0x69, 0x7b, 0x32, 0x69, 0x19, 0x70, 0x3b, 0xac, 0x03, 0x1c, 0xae,
        0x7f, 0x60,
    ];
    let rfc_public: [u8; 32] = [
        0xd7, 0x5a, 0x98, 0x01, 0x82, 0xb1, 0x0a, 0xb7, 0xd5, 0x4b, 0xfe, 0xd3, 0xc9, 0x64, 0x07,
        0x3a, 0x0e, 0xe1, 0x72, 0xf3, 0xda, 0xa6, 0x23, 0x25, 0xaf, 0x02, 0x1a, 0x68, 0xf7, 0x07,
        0x51, 0x1a,
    ];
    let mut store = slot_arg(6);
    store.push(CURVE_ED25519);
    store.extend_from_slice(&[0; 12]);
    store.extend_from_slice(&seed);
    assert_eq!(
        host.l3(&bus, CMD_ECC_STORE, &store).unwrap(),
        vec![RESULT_OK]
    );
    for slot in [5u16, 6] {
        let read = host.l3(&bus, CMD_ECC_READ, &slot_arg(slot)).unwrap();
        assert_eq!(read.len(), 48, "API Table 30: RES_SIZE 0x30 for Ed25519");
        assert_eq!(read[1], CURVE_ED25519);
        let mut public = [0u8; 32];
        public.copy_from_slice(&read[16..48]);
        if slot == 6 {
            assert_eq!(public, rfc_public);
        }
        for message in [&b""[..], &[0x5c; 4096][..]] {
            let mut sign = slot_arg(slot);
            sign.extend_from_slice(&[0; 13]);
            sign.extend_from_slice(message);
            let sig = host.l3(&bus, CMD_EDDSA_SIGN, &sign).unwrap();
            assert_eq!(sig.len(), 80);
            let mut rs = [0u8; 64];
            rs.copy_from_slice(&sig[16..80]);
            Ed25519PublicKey::from_bytes(public)
                .verify(message, &Ed25519Signature::from_bytes(rs))
                .expect("the signature verifies");
        }
    }
    let mut sign = slot_arg(7);
    sign.extend_from_slice(&[0; 13]);
    assert_eq!(
        host.l3(&bus, CMD_EDDSA_SIGN, &sign).unwrap(),
        vec![RESULT_INVALID_KEY]
    );
}

// ---------------------------------------------------------------------------
// MAC-and-Destroy, driven by the PIN scheme of AN002 §3.4-3.5
// ---------------------------------------------------------------------------

/// The host's KDF: HMAC-SHA-256, one of AN002 §3.3's suggestions.
fn kdf(key: &[u8], data: &[u8]) -> [u8; 32] {
    HmacSha256::mac(key, data)
}

fn mac_and_destroy(host: &mut Host, bus: &SpiBus, slot: u16, v: &[u8; 32]) -> [u8; 32] {
    let mut cmd = slot_arg(slot);
    cmd.push(0);
    cmd.extend_from_slice(v);
    let out = host.l3(bus, CMD_MAC_AND_DESTROY, &cmd).unwrap();
    assert_eq!(out.len(), 36, "API Table 37: RES_SIZE 0x24");
    assert_eq!(out[0], RESULT_OK);
    let mut w = [0u8; 32];
    w.copy_from_slice(&out[4..]);
    w
}

/// What the host keeps in its own NVM (AN002 §3.3).
struct PinStore {
    remaining: usize,
    tag: [u8; 32],
    ciphertexts: Vec<[u8; 32]>,
}

const ATTEMPTS: usize = 3;

fn xor(a: &[u8; 32], b: &[u8; 32]) -> [u8; 32] {
    core::array::from_fn(|i| a[i] ^ b[i])
}

/// AN002 §3.4, New PIN Setup, with XOR as ENC (which §3.3's note allows for
/// exactly this construction).
fn pin_setup(host: &mut Host, bus: &SpiBus, pin: &[u8], s: [u8; 32]) -> (PinStore, [u8; 32]) {
    let tag = kdf(&s, &[0x00]);
    let u = kdf(&s, &[0x01]);
    let v = kdf(&[0; 32], pin);
    let mut ciphertexts = Vec::new();
    for i in 0..ATTEMPTS as u16 {
        let _ = mac_and_destroy(host, bus, i, &u);
        let w = mac_and_destroy(host, bus, i, &v);
        let k = kdf(&w, pin);
        ciphertexts.push(xor(&k, &s));
        let _ = mac_and_destroy(host, bus, i, &u);
    }
    let store = PinStore {
        remaining: ATTEMPTS,
        tag,
        ciphertexts,
    };
    (store, kdf(&s, &[0x02]))
}

/// AN002 §3.5, PIN Entry Check.
fn pin_check(host: &mut Host, bus: &SpiBus, store: &mut PinStore, pin: &[u8]) -> Option<[u8; 32]> {
    if store.remaining == 0 {
        return None;
    }
    store.remaining -= 1;
    let i = store.remaining;
    let v = kdf(&[0; 32], pin);
    let w = mac_and_destroy(host, bus, i as u16, &v);
    let k = kdf(&w, pin);
    let s = xor(&k, &store.ciphertexts[i]);
    if kdf(&s, &[0x00]) != store.tag {
        return None;
    }
    let u = kdf(&s, &[0x01]);
    for j in i..ATTEMPTS {
        let _ = mac_and_destroy(host, bus, j as u16, &u);
    }
    store.remaining = ATTEMPTS;
    Some(kdf(&s, &[0x02]))
}

#[test]
fn mac_and_destroy_regenerates_on_the_right_pin_and_destroys_on_the_wrong_one() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    let (mut store, key) = pin_setup(&mut host, &bus, b"1234", [0x9e; 32]);

    // The right PIN gives the key back, and resets the attempts.
    assert_eq!(pin_check(&mut host, &bus, &mut store, b"1234"), Some(key));
    assert_eq!(store.remaining, ATTEMPTS);
    // Two wrong guesses, then the right one: the slot that answered it was
    // regenerated by the last success, so it still works.
    assert_eq!(pin_check(&mut host, &bus, &mut store, b"0000"), None);
    assert_eq!(pin_check(&mut host, &bus, &mut store, b"1111"), None);
    assert_eq!(pin_check(&mut host, &bus, &mut store, b"1234"), Some(key));
    // And the slots the wrong guesses burned were initialised again: three
    // more attempts are available, and the right PIN still works at the last.
    assert_eq!(pin_check(&mut host, &bus, &mut store, b"0000"), None);
    assert_eq!(pin_check(&mut host, &bus, &mut store, b"0001"), None);
    assert_eq!(pin_check(&mut host, &bus, &mut store, b"1234"), Some(key));

    // Out of attempts: every slot has been destroyed by a wrong guess. Even a
    // host that cheats by resetting its own counter cannot get the key back,
    // because the slot contents are gone — which is the scheme's point.
    for wrong in [b"0000", b"0001", b"0002"] {
        assert_eq!(pin_check(&mut host, &bus, &mut store, wrong), None);
    }
    assert_eq!(pin_check(&mut host, &bus, &mut store, b"1234"), None);
    store.remaining = ATTEMPTS;
    assert_eq!(pin_check(&mut host, &bus, &mut store, b"1234"), None);
}

#[test]
fn mac_and_destroy_output_depends_on_the_slot_and_the_chip() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    let v = [0x10; 32];
    let a = mac_and_destroy(&mut host, &bus, 0, &v);
    let b = mac_and_destroy(&mut host, &bus, 1, &v);
    assert_ne!(a, b, "the slot index is an input (AN002 Appendix C)");
    // Same input, same slot, run twice: the second sees the first's V2, so
    // the output changes even though the input did not.
    let c = mac_and_destroy(&mut host, &bus, 0, &v);
    let d = mac_and_destroy(&mut host, &bus, 0, &v);
    assert_eq!(c, d, "V1 = V2 = F1(v || 0) both times after the first");
    assert_ne!(a, c, "the first call saw an erased slot");
    let (dev2, bus2) = build(
        Props::new()
            .with("seed", Value::Uint(99))
            .with("pairing-key-0", Value::Str(hex(&pubkey(SH0_PRIV)))),
    );
    let mut host2 = session(&dev2, &bus2);
    let _ = mac_and_destroy(&mut host2, &bus2, 0, &v);
    assert_ne!(
        mac_and_destroy(&mut host2, &bus2, 0, &v),
        c,
        "KFA and KFB are per chip"
    );
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

fn save(dev: &Tropic01) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("tropic", CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("tropic", CLASS.name, CLASS.version).unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn restore(bytes: &[u8]) -> (Tropic01, Arc<SpiBus>) {
    let (dev, bus) = provisioned();
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load("tropic", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    dev.load(&mut chunk.reader()).unwrap();
    (dev, bus)
}

#[test]
fn a_part_mid_session_round_trips_to_an_identical_chunk() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    // Something in every corner: keys, data, a counter, a MAC-and-Destroy
    // slot, both streams moved, and a split result half read.
    let mut gen_cmd = slot_arg(0);
    gen_cmd.push(CURVE_ED25519);
    host.l3(&bus, CMD_ECC_GENERATE, &gen_cmd).unwrap();
    let mut write = slot_arg(7);
    write.push(0);
    write.extend_from_slice(b"user data");
    host.l3(&bus, CMD_R_MEM_WRITE, &write).unwrap();
    let mut init = slot_arg(3);
    init.push(0);
    init.extend_from_slice(&9u32.to_le_bytes());
    host.l3(&bus, CMD_MCOUNTER_INIT, &init).unwrap();
    let _ = mac_and_destroy(&mut host, &bus, 5, &[1; 32]);
    host.l3(&bus, CMD_RANDOM, &[16]).unwrap();

    // A 300-byte Ping: send it all, read the first result chunk only.
    let message = vec![0x3cu8; 300];
    let mut body = vec![CMD_PING];
    body.extend_from_slice(&message);
    let iv = l3_iv(host.n);
    let tag = Gcm::new(Aes256::new(&host.kcmd)).encrypt(&iv, &[], &mut body);
    let mut packet = (body.len() as u16).to_le_bytes().to_vec();
    packet.extend_from_slice(&body);
    packet.extend_from_slice(&tag);
    let (a, b) = packet.split_at(MAX_L2_DATA);
    assert_eq!(l2(&bus, REQ_ENCRYPTED_CMD, a).0, STATUS_REQ_CONT);
    assert_eq!(l2(&bus, REQ_ENCRYPTED_CMD, b).0, STATUS_REQ_OK);
    let (_, status, first) = get_response(&bus);
    assert_eq!(status, STATUS_RES_CONT);

    let bytes = save(&dev);
    let (other, bus2) = restore(&bytes);
    assert_eq!(
        save(&other),
        bytes,
        "the restored part saves the same chunk"
    );

    // The restored part finishes the result the first part was in the middle
    // of, and the session carries on.
    let mut result = first;
    loop {
        let (_, status, piece) = get_response(&bus2);
        result.extend_from_slice(&piece);
        if status == STATUS_RES_OK {
            break;
        }
    }
    let size = usize::from(u16::from_le_bytes([result[0], result[1]]));
    let mut plain = result[2..2 + size].to_vec();
    let mut rtag = [0u8; 16];
    rtag.copy_from_slice(&result[2 + size..]);
    Gcm::new(Aes256::new(&host.kres))
        .decrypt(&iv, &[], &mut plain, &rtag)
        .unwrap();
    assert_eq!(&plain[1..], &message[..]);
    host.n += 1;
    let read = host.l3(&bus2, CMD_R_MEM_READ, &slot_arg(7)).unwrap();
    assert_eq!(&read[4..], b"user data");
}

#[test]
fn a_part_caught_mid_frame_round_trips() {
    let (dev, bus) = provisioned();
    frame(&bus, &request(REQ_GET_INFO, &[INFO_CHIP_ID, 0]));
    bus.select(Some(ChipSelect(0)));
    assert_eq!(bus.transfer(u32::from(GET_RESPONSE)), u32::from(CHIP_READY));
    assert_eq!(bus.transfer(0), u32::from(STATUS_REQ_OK));
    let bytes = save(&dev);
    let (other, _) = restore(&bytes);
    assert_eq!(save(&other), bytes);
    // The restored part is still selected and mid-response: the next byte is
    // RSP_LEN. Its own bus never selected it, so drive the part directly.
    assert_eq!(other.slave().transfer(0), 128);
    bus.select(None);
}

#[test]
fn a_power_cycle_keeps_the_memories_and_drops_the_session() {
    let (dev, bus) = provisioned();
    let mut host = session(&dev, &bus);
    let mut init = slot_arg(0);
    init.push(0);
    init.extend_from_slice(&5u32.to_le_bytes());
    host.l3(&bus, CMD_MCOUNTER_INIT, &init).unwrap();
    dev.reset(ResetKind::Cold);
    assert!(!dev.in_session());
    let mut host = session(&dev, &bus);
    let get = host.l3(&bus, CMD_MCOUNTER_GET, &slot_arg(0)).unwrap();
    assert_eq!(&get[4..], &5u32.to_le_bytes(), "DS §7.10: non-volatile");
}

#[test]
fn bad_properties_are_refused() {
    assert!(Tropic01::new(&Props::new().with("pairing-key-0", Value::Str("12".into()))).is_err());
    assert!(
        Tropic01::new(&Props::new().with("chip-id", Value::Media(Media::new("c", vec![0u8; 129]))))
            .is_err()
    );
    assert!(Tropic01::new(&Props::new().with("bogus", Value::Uint(1))).is_err());
}
