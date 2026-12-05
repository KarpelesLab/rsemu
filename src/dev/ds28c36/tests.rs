//! Tests for the DS28C36B model.
//!
//! Written against issue #28's interface spec comment: §9's vectors V0–V6 (the
//! comment's own computations, with made-up keys) and its Coldcard-grounded
//! scenarios, plus the flows of §6. The host side of each exchange is written
//! here the way the spec says the bootloader does it, so a test is a small
//! Coldcard and a disagreement is either a bug in the model or a misreading of
//! one paragraph of that comment.

use super::*;

use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Deferred, Device, ExportId, ResetKind};
use crate::core::entropy::EntropyMeter;
use crate::core::hosts::HostObjects;
use crate::core::props::{Media, Value};
use crate::core::space::{RamStore, RequesterId};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

/// The spec's made-up ROM ID (§9).
const ROMID: [u8; 8] = [0x4c, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];

/// The spec's made-up secret A: `00 01 … 1f` (§9).
fn secret_a() -> [u8; 32] {
    core::array::from_fn(|i| i as u8)
}

/// `start, start+1, …` for `N` bytes.
fn ramp<const N: usize>(start: u8) -> [u8; N] {
    core::array::from_fn(|i| start.wrapping_add(i as u8))
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

/// A part with the given properties on a bus of its own, seeded as if
/// realized at `ds28c36`.
fn build(props: &[(&str, Value)]) -> (Ds28c36, Arc<I2cBus>) {
    let mut p = Props::new();
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    let dev = Ds28c36::new(&p).expect("it builds");
    dev.seed_from_path("ds28c36");
    let bus = Arc::new(I2cBus::new());
    bus.attach(dev.slave()).expect("room on the bus");
    (dev, bus)
}

/// A blank part (spec §7.2 (A)).
fn blank() -> (Ds28c36, Arc<I2cBus>) {
    build(&[("seed", Value::Uint(1))])
}

/// An EEPROM image, pages 0–28, starting from the blank factory state.
fn image(edit: impl FnOnce(&mut [[u8; 32]; 29])) -> Value {
    let mut pages = [[0u8; 32]; 29];
    for (i, page) in pages.iter_mut().enumerate() {
        *page = blank_pages()[i];
    }
    pages[usize::from(PAGE_ROM_OPTIONS)][ROM_ID_FIELD].copy_from_slice(&ROMID);
    pages[usize::from(PAGE_SECRET_A)] = secret_a();
    edit(&mut pages);
    Value::Media(Media::new("image", pages.concat()))
}

/// Protection bytes for pages 0–28.
fn protection(edit: impl FnOnce(&mut [u8; 29])) -> Value {
    let mut prot = [0u8; 29];
    edit(&mut prot);
    Value::Media(Media::new("protection", prot.to_vec()))
}

/// A pre-provisioned part (spec §7.2 (B)) with the spec's ROM ID and secret A.
fn provisioned(
    edit: impl FnOnce(&mut [[u8; 32]; 29]),
    prot: impl FnOnce(&mut [u8; 29]),
) -> (Ds28c36, Arc<I2cBus>) {
    build(&[("image", image(edit)), ("protection", protection(prot))])
}

// ---------------------------------------------------------------------------
// The host side of the transport (spec §3)
// ---------------------------------------------------------------------------

/// One command write: `opcode, length, payload`, one transaction, a STOP.
fn send(bus: &I2cBus, opcode: u8, payload: &[u8]) {
    assert_eq!(
        bus.start(Address::Seven(ADDRESS), Direction::Write),
        Ack::Ack,
        "spec §3: a command write is always acknowledged"
    );
    assert_eq!(bus.write(opcode), Ack::Ack);
    assert_eq!(bus.write(payload.len() as u8), Ack::Ack);
    for byte in payload {
        assert_eq!(bus.write(*byte), Ack::Ack);
    }
    bus.stop();
}

/// One attempt at reading `n` bytes; `None` if the address was NACKed.
fn try_read(bus: &I2cBus, n: usize) -> Option<Vec<u8>> {
    if bus.start(Address::Seven(ADDRESS), Direction::Read) != Ack::Ack {
        bus.stop();
        return None;
    }
    let out = (0..n)
        .map(|i| bus.read(if i + 1 == n { Ack::Nack } else { Ack::Ack }))
        .collect();
    bus.stop();
    Some(out)
}

/// The host's poll: up to 300 reads, 1 ms (1000 ticks) apart (spec §3).
/// Returns the frame and how many milliseconds of waiting it took.
fn poll(dev: &Ds28c36, bus: &I2cBus, n: usize) -> (Vec<u8>, u64) {
    for attempt in 0..300 {
        if let Some(frame) = try_read(bus, n) {
            return (frame, attempt);
        }
        dev.advance_to(dev.ticks() + 1_000);
    }
    panic!("spec §3: the host gives up after 300 polls");
}

/// Send a command and collect its `n`-byte answer, checking the count byte.
fn call(dev: &Ds28c36, bus: &I2cBus, opcode: u8, payload: &[u8], n: usize) -> Vec<u8> {
    send(bus, opcode, payload);
    let (frame, _) = poll(dev, bus, n);
    frame
}

/// A command whose answer is `01, result`.
fn status(dev: &Ds28c36, bus: &I2cBus, opcode: u8, payload: &[u8]) -> u8 {
    let frame = call(dev, bus, opcode, payload, 2);
    assert_eq!(
        frame[0], 0x01,
        "a two-byte answer counts one byte after itself"
    );
    frame[1]
}

/// Write Buffer: no read follows (spec §4 notes).
fn write_buffer(bus: &I2cBus, data: &[u8]) {
    send(bus, OP_WRITE_BUFFER, data);
}

/// Read Memory, returning the page.
fn read_memory(dev: &Ds28c36, bus: &I2cBus, page: u8) -> [u8; 32] {
    let frame = call(dev, bus, OP_READ_MEMORY, &[page], 34);
    assert_eq!(&frame[..2], &[0x21, RESULT_OK], "page {page}");
    array32(&frame[2..])
}

/// Write Memory's result.
fn write_memory(dev: &Ds28c36, bus: &I2cBus, page: u8, data: &[u8; 32]) -> u8 {
    let mut payload = vec![page];
    payload.extend_from_slice(data);
    status(dev, bus, OP_WRITE_MEMORY, &payload)
}

/// Page Auth with a host challenge, returning the MAC.
fn page_auth(dev: &Ds28c36, bus: &I2cBus, param: u8, challenge: &[u8; 32]) -> [u8; 32] {
    write_buffer(bus, challenge);
    let frame = call(dev, bus, OP_PAGE_AUTH, &[param], 34);
    assert_eq!(&frame[..2], &[0x21, RESULT_OK], "param {param:#04x}");
    array32(&frame[2..])
}

/// The host's verified encrypted read (spec §4.2): `4B` then a `A5` of the
/// same page under the same key, checked against the decrypted plaintext.
fn verified_read(dev: &Ds28c36, bus: &I2cBus, page: u8, key_sel: u8, key: &[u8; 32]) -> [u8; 32] {
    let frame = call(dev, bus, OP_ENCRYPTED_READ, &[(key_sel << 6) | page], 42);
    assert_eq!(&frame[..2], &[0x29, RESULT_OK]);
    let mut chal = [0u8; 8];
    chal.copy_from_slice(&frame[2..10]);
    let romid = dev.rom_id();
    let pad = otp(key, &chal, &romid, page);
    let plain: [u8; 32] = core::array::from_fn(|i| frame[10 + i] ^ pad[i]);
    let challenge = ramp::<32>(0x30);
    let mac = page_auth(dev, bus, (key_sel << 5) | page, &challenge);
    assert_eq!(
        mac,
        page_auth_mac(key, &romid, &plain, &challenge, page),
        "spec §4.2: the Page Auth checks the decrypted plaintext"
    );
    plain
}

/// The host's encrypted write (spec §4.3), with `old` as it learned it.
fn encrypted_write(
    dev: &Ds28c36,
    bus: &I2cBus,
    page: u8,
    key: &[u8; 32],
    old: &[u8; 32],
    new: &[u8; 32],
    host_chal: &[u8; 8],
) -> u8 {
    let romid = dev.rom_id();
    let pad = otp(key, host_chal, &romid, page | 0x80);
    let auth = write_auth(key, &romid, old, new, page);
    let mut buffer = auth.to_vec();
    buffer.extend_from_slice(host_chal);
    write_buffer(bus, &buffer);
    let mut payload = vec![page];
    payload.extend((0..32).map(|i| new[i] ^ pad[i]));
    status(dev, bus, OP_ENCRYPTED_WRITE, &payload)
}

// ---------------------------------------------------------------------------
// Vectors (spec §9)
// ---------------------------------------------------------------------------

#[test]
fn v0_hmac_is_rfc_2104() {
    assert_eq!(
        hmac(&secret_a(), &[b"abcd"]).to_vec(),
        hex("ce5ab0733fe9b6f0767e841868c523e7db0c60d1fe6f276399fdee63d61d6c5b")
    );
}

#[test]
fn v1_page_auth_of_page_28_under_key_a() {
    let page28 = hex("0000000011121314151617180000000000000000000000004c11223344556677");
    let (dev, bus) = provisioned(
        |pages| pages[usize::from(PAGE_ROM_OPTIONS)].copy_from_slice(&page28),
        |_| {},
    );
    // No Read Memory first: that would re-roll the field (§8).
    let mac = page_auth(&dev, &bus, PAGE_ROM_OPTIONS, &ramp::<32>(0xa0));
    let expect = hex("d8d299bf18b4ae4645b7b637d929da127219ddd93b8df9fcb9cce37ea8cd63ad");
    assert_eq!(mac.to_vec(), expect);
    // The wrong `secret ‖ body ‖ secret` construction gives 63049ff5…751b3e37
    // (spec §2, §9). A model emitting that is carrying the old bug.
    assert_ne!(&mac[..4], &[0x63, 0x04, 0x9f, 0xf5]);
}

#[test]
fn v2_encrypted_read_pad_and_a_device_read_that_decrypts() {
    let pad = otp(&secret_a(), &ramp::<8>(0xc0), &ROMID, 0);
    assert_eq!(
        pad.to_vec(),
        hex("ec1a0c0d29bb8ed413ff857dff981df349024f9a5416b0f697c5fa41a78804bb"),
        "plaintext zeros, so the ciphertext is the pad"
    );
    // The device draws its own challenge; what can be checked is that the
    // host's decryption under that challenge gives the page back.
    let (dev, bus) = provisioned(|pages| pages[0] = [0; 32], |prot| prot[0] = PROT_EPH);
    assert_eq!(verified_read(&dev, &bus, 0, KEY_A, &secret_a()), [0; 32]);
}

#[test]
fn v3_encrypted_write_vectors_and_the_device_accepting_them() {
    let key = secret_a();
    let new = [0x55u8; 32];
    let chal = ramp::<8>(0xd0);
    let pad = otp(&key, &chal, &ROMID, 0x83);
    assert_eq!(
        pad.to_vec(),
        hex("1fa3dde7c516cf9484193d22ed9fed3bb95ef4b88259e89e54b2e31e5346e6a9")
    );
    let ct: Vec<u8> = (0..32).map(|i| new[i] ^ pad[i]).collect();
    assert_eq!(
        ct,
        hex("4af688b290439ac1d14c6877b8cab86eec0ba1edd70cbdcb01e7b64b0613b3fc")
    );
    assert_eq!(
        write_auth(&key, &ROMID, &[0; 32], &new, 3).to_vec(),
        hex("7cacd1fabdc6cea432b3922dff971bef216e63c30013fb2eac7631af42066a95")
    );

    // Scenario 4, second half: the device takes the V3 write, and a following
    // 4B + A5 round-trips 55×32.
    let (dev, bus) = provisioned(|pages| pages[3] = [0; 32], |prot| prot[3] = PROT_EPH);
    assert_eq!(
        encrypted_write(&dev, &bus, 3, &key, &[0; 32], &new, &chal),
        RESULT_OK
    );
    assert_eq!(dev.page(3), Some(new));
    assert_eq!(verified_read(&dev, &bus, 3, KEY_A, &key), new);
}

#[test]
fn v4_and_v5_host_side_trick_pin_and_stretch_input() {
    // Pure MCU-side computations (spec §6.3, §6.4) that never touch the part,
    // kept because they pin the primitives the host combines with it.
    let trick_key = [0x42u8; 32];
    let inner = hmac(&trick_key, &[b"12-34"]);
    let t1: [u8; 32] = array32(Sha256::digest(&inner).as_ref());
    let t = Sha256::digest(&t1);
    assert_eq!(
        t.as_ref().to_vec(),
        hex("63b2fe24be546727599c55665db004f682281b99611d9b509907597c939edfd8")
    );
    // The slot page with the wipe flag (00 80) and argument 0: the last four
    // bytes are t[28:32] XOR 00 80 00 00.
    let mut slot = array32(t.as_ref());
    slot[29] ^= 0x80;
    assert_eq!(&slot[24..], &hex("9907597c931edfd8")[..]);

    let purpose: u32 = 0x334d_1858;
    let b = hmac(&trick_key, &[&[0u8; 32], &purpose.to_le_bytes()]);
    assert_eq!(
        b.to_vec(),
        hex("578adc7238dbb35656e6e7b10bcd7f6f79a3718bc0d65f83ebe25d5527abdfdb")
    );
}

/// Private key A, ephemeral T and the authority C of the V6 fixture.
fn v6_keys() -> (EcdsaPrivateKey, EcdsaPrivateKey, EcdsaPrivateKey) {
    (
        EcdsaPrivateKey::from_bytes(&[0x11; 32]).unwrap(),
        EcdsaPrivateKey::from_bytes(&[0x22; 32]).unwrap(),
        // The authority is not in V6; any key will do, since the spec's md is
        // what it signs.
        EcdsaPrivateKey::from_bytes(&[0x33; 32]).unwrap(),
    )
}

fn xy(key: &EcdsaPrivateKey) -> [u8; 64] {
    let sec1 = key.public_key().to_sec1();
    core::array::from_fn(|i| sec1[1 + i])
}

/// A part set up as after Coldcard's SE1 setup: private key A = 11×32, public
/// key C the authority, a hard key on page 15 locked `C2`, page 20 `23`.
fn v6_part(hard: [u8; 32]) -> (Ds28c36, Arc<I2cBus>) {
    let (a, _, c) = v6_keys();
    let c_xy = xy(&c);
    let a_xy = xy(&a);
    provisioned(
        |pages| {
            pages[usize::from(PAGE_PRIVKEY_A)] = [0x11; 32];
            pages[16].copy_from_slice(&a_xy[..32]);
            pages[17].copy_from_slice(&a_xy[32..]);
            pages[20].copy_from_slice(&c_xy[..32]);
            pages[21].copy_from_slice(&c_xy[32..]);
            pages[15] = hard;
        },
        |prot| {
            prot[15] = PROT_WP | PROT_ECH | PROT_ECW;
            prot[20] = PROT_WP | PROT_RP | PROT_AUTH;
        },
    )
}

/// The host half of §6.7 step 2 up to the `A8`: T into 30/31, 64 bytes into
/// the buffer, and the authority's signature. Returns the `A8` result.
fn authenticate(dev: &Ds28c36, bus: &I2cBus, signer: &EcdsaPrivateKey, md: &[u8; 32]) -> u8 {
    let (_, t, _) = v6_keys();
    let t_xy = xy(&t);
    assert_eq!(write_memory(dev, bus, 30, &array32(&t_xy[..32])), RESULT_OK);
    assert_eq!(write_memory(dev, bus, 31, &array32(&t_xy[32..])), RESULT_OK);
    write_buffer(bus, &ramp::<64>(0x40));
    let sig = signer.sign_prehash::<Sha256>(md).unwrap();
    let mut payload = vec![0xfa];
    payload.extend_from_slice(&sig.to_bytes());
    status(dev, bus, OP_AUTH_PUBKEY, &payload)
}

/// The spec's clear sequence (§6.6).
fn clear_sequence(dev: &Ds28c36, bus: &I2cBus) {
    assert_eq!(write_memory(dev, bus, 30, &[0; 32]), RESULT_OK);
    assert_eq!(write_memory(dev, bus, 31, &[0; 32]), RESULT_OK);
    write_buffer(bus, &[0; 32]);
    assert_eq!(status(dev, bus, OP_COMPUTE_S, &[0x80, 0x00]), RESULT_OK);
}

#[test]
fn v6_authenticate_public_key_derives_s_and_opens_the_hard_key() {
    let (a, t, c) = v6_keys();
    // The spec's printed halves of the public keys.
    let a_xy = xy(&a);
    assert_eq!(&a_xy[..4], &hex("0217e617")[..]);
    // The spec prints A as `0217e617…82d4ed19 ‖ 4a7debcb…306e5794`. The 64
    // bytes agree, but its `‖` sits one byte late: X really ends `…0282d4ed`
    // and Y starts `194a7deb…` (checked independently). So the fragment is
    // asserted where it lies in X‖Y, at bytes 29..37.
    assert_eq!(&a_xy[29..37], &hex("82d4ed194a7debcb")[..]);
    assert_eq!(&a_xy[60..], &hex("306e5794")[..]);
    let t_xy = xy(&t);
    assert_eq!(&t_xy[..4], &hex("d65a9397")[..]);
    assert_eq!(&t_xy[28..36], &hex("48589cf350185e89")[..]);
    assert_eq!(&t_xy[60..], &hex("e9c91285")[..]);

    let md = auth_pubkey_digest(&t_xy, &ramp::<32>(0x40));
    assert_eq!(
        md.to_vec(),
        hex("704b30082db8282cd95c40ae2f9bb9005cae4e6701cb7019a431e1e7cf136764")
    );
    let x = EcdhPrivateKey::from_bytes(&[0x11; 32])
        .unwrap()
        .diffie_hellman(&t.public_key())
        .unwrap();
    assert_eq!(
        x.to_vec(),
        hex("ccfc261f58193c98ca4ad4a53bbac6f0ee29bc4d48438090446908622ca79af6")
    );
    let s = hex("82c27d77df03beff172b4c8b4d938a6c2458c6df6bad746daf9826d2e878b438");
    assert_eq!(ecdh_secret(&x, &ramp::<32>(0x60)).to_vec(), s);

    let hard = ramp::<32>(0x90);
    let (dev, bus) = v6_part(hard);
    assert_eq!(authenticate(&dev, &bus, &c, &md), RESULT_OK);
    assert_eq!(dev.secret_s().to_vec(), s, "the device derived V6's S");
    assert!(dev.s_from_ecdh());
    // §6.7: `4B(0x8F)` + `87` + `A5(0x4F)` under S.
    assert_eq!(verified_read(&dev, &bus, 15, KEY_S, &dev.secret_s()), hard);
    clear_sequence(&dev, &bus);
    assert!(!dev.s_from_ecdh());
    assert_eq!(dev.page(30), Some([0; 32]));
}

// ---------------------------------------------------------------------------
// Scenarios (spec §9)
// ---------------------------------------------------------------------------

#[test]
fn s1_a_read_while_busy_is_nacked_and_a_write_never_is() {
    let (dev, bus) = provisioned(|_| {}, |_| {});
    send(&bus, OP_READ_MEMORY, &[0]);
    assert!(dev.busy());
    assert_eq!(try_read(&bus, 34), None, "busy: the address NACKs");
    // A write is acknowledged even now; Write Buffer replaces nothing the host
    // will read, and the Read Memory after it is the one that answers.
    write_buffer(&bus, &[0; 32]);
    send(&bus, OP_READ_MEMORY, &[PAGE_COUNTER]);
    let (frame, waited) = poll(&dev, &bus, 34);
    assert_eq!(&frame[..5], &[0x21, RESULT_OK, 0xff, 0xff, 0xff]);
    assert_eq!(waited, 1, "tRM: one failed poll, then the answer");

    // After 87 the part is not busy at all: the next command goes straight in
    // and nothing is NACKed.
    write_buffer(&bus, &[0; 32]);
    assert!(!dev.busy());
}

#[test]
fn s2_the_count_byte_is_the_read_length_minus_one() {
    let (dev, bus) = provisioned(|_| {}, |prot| prot[0] = PROT_EPH);
    assert_eq!(write_memory(&dev, &bus, 5, &[1; 32]), RESULT_OK); // N = 2
    let f34 = call(&dev, &bus, OP_READ_MEMORY, &[5], 34);
    assert_eq!(usize::from(f34[0]), 33);
    let f42 = call(&dev, &bus, OP_ENCRYPTED_READ, &[0], 42);
    assert_eq!(usize::from(f42[0]), 41);
}

#[test]
fn s3_page_auth_packs_the_key_at_6_5_and_the_encrypted_pair_at_7_6() {
    let (dev, bus) = provisioned(
        |pages| pages[27][..3].copy_from_slice(&[0x80, 0, 0]),
        |_| {},
    );
    // Make an S to key with.
    write_buffer(&bus, &[0; 32]);
    assert_eq!(status(&dev, &bus, OP_COMPUTE_S, &[0x80, 0x00]), RESULT_OK);
    let s = dev.secret_s();
    // 0x5B is page 27 under S, not page 27 + 0x40.
    let challenge = ramp::<32>(7);
    let mac = page_auth(&dev, &bus, 0x5b, &challenge);
    let page27 = dev.page(27).unwrap();
    assert_eq!(
        mac,
        page_auth_mac(&s, &dev.rom_id(), &page27, &challenge, 27)
    );
    // 0x4B's 0x80|page is S; its 0x40|page would be selector 1, which no
    // source grounds, and is refused.
    assert_eq!(
        call(&dev, &bus, OP_ENCRYPTED_READ, &[0x40 | 3], 42)[..2],
        [0x01, RESULT_BAD_PARAM]
    );
}

#[test]
fn s4_a_corrupted_auth_leaves_the_page_and_fails() {
    let (dev, bus) = provisioned(|pages| pages[3] = [0; 32], |prot| prot[3] = PROT_EPH);
    let key = secret_a();
    let new = [0x55u8; 32];
    let chal = ramp::<8>(0xd0);
    let romid = dev.rom_id();
    let pad = otp(&key, &chal, &romid, 0x83);
    let mut auth = write_auth(&key, &romid, &[0; 32], &new, 3);
    auth[0] ^= 1;
    let mut buffer = auth.to_vec();
    buffer.extend_from_slice(&chal);
    write_buffer(&bus, &buffer);
    let mut payload = vec![3];
    payload.extend((0..32).map(|i| new[i] ^ pad[i]));
    assert_ne!(status(&dev, &bus, OP_ENCRYPTED_WRITE, &payload), RESULT_OK);
    assert_eq!(dev.page(3), Some([0; 32]));
    // And a write that claims the wrong `old` is the same refusal.
    assert_ne!(
        encrypted_write(&dev, &bus, 3, &key, &[1; 32], &new, &chal),
        RESULT_OK
    );
    assert_eq!(dev.page(3), Some([0; 32]));
}

#[test]
fn the_entropy_meter_counts_the_random_field_and_what_the_part_keeps() {
    let (dev, bus) = provisioned(|_| {}, |prot| prot[0] = PROT_EPH);
    let meter = Device::export(&dev, ExportId::ENTROPY_METER)
        .and_then(|e| EntropyMeter::from_export(&e))
        .expect("the part publishes a meter");
    assert!(Arc::ptr_eq(&meter, dev.entropy_meter()));
    let counts = || (meter.draws(), meter.delivered(), meter.internal());

    // Every read of page 28 re-draws the 8-byte field; other pages draw nothing.
    read_memory(&dev, &bus, PAGE_ROM_OPTIONS);
    read_memory(&dev, &bus, PAGE_ROM_OPTIONS);
    read_memory(&dev, &bus, 5);
    assert_eq!(counts(), (2, 16, 0));

    // The Encrypted Read challenge, a Compute S and a generated key are kept.
    assert_eq!(call(&dev, &bus, OP_ENCRYPTED_READ, &[0], 42)[1], RESULT_OK);
    assert_eq!(counts(), (3, 16, 8));
    write_buffer(&bus, &[0; 32]);
    assert_eq!(status(&dev, &bus, OP_COMPUTE_S, &[0x80, 0x00]), RESULT_OK);
    assert_eq!(counts(), (4, 16, 40));
    assert_eq!(status(&dev, &bus, OP_GENERATE_KEY, &[0x00]), RESULT_OK);
    assert_eq!(counts(), (5, 16, 72));

    // A refused command counts nothing.
    assert_ne!(status(&dev, &bus, OP_COMPUTE_S, &[0x81, 0x00]), RESULT_OK);
    assert_eq!(counts(), (5, 16, 72));
}

#[test]
fn s5_the_page_28_field_rerolls_per_read_and_stays_latched_for_auth() {
    let (dev, bus) = blank();
    let first = read_memory(&dev, &bus, PAGE_ROM_OPTIONS);
    let second = read_memory(&dev, &bus, PAGE_ROM_OPTIONS);
    assert_ne!(first[ROM_RANDOM_FIELD], second[ROM_RANDOM_FIELD]);
    assert_eq!(first[ROM_ID_FIELD], second[ROM_ID_FIELD]);
    assert_eq!(second[1], 0x00, "§5.1: the anonymous flag reads 00");
    // The MAC covers the value the last read returned.
    let challenge = ramp::<32>(0x10);
    let mac = page_auth(&dev, &bus, PAGE_ROM_OPTIONS, &challenge);
    let key = dev.page(PAGE_SECRET_A).unwrap();
    assert_eq!(
        mac,
        page_auth_mac(&key, &dev.rom_id(), &second, &challenge, PAGE_ROM_OPTIONS)
    );
}

#[test]
fn s6_a8_refuses_a_wrong_digest_or_signer_and_the_clear_closes_page_15() {
    let (_, t, c) = v6_keys();
    let md = auth_pubkey_digest(&xy(&t), &ramp::<32>(0x40));
    let (dev, bus) = v6_part([9; 32]);
    let mut wrong = md;
    wrong[0] ^= 1;
    assert_eq!(authenticate(&dev, &bus, &c, &wrong), RESULT_PROTECTED);
    let stranger = EcdsaPrivateKey::from_bytes(&[0x44; 32]).unwrap();
    assert_eq!(authenticate(&dev, &bus, &stranger, &md), RESULT_PROTECTED);
    assert!(!dev.s_from_ecdh());
    // Without an ECDH-derived S the ECH page is closed (inferred gate)…
    assert_eq!(
        call(&dev, &bus, OP_ENCRYPTED_READ, &[0x8f], 42)[..2],
        [0x01, RESULT_PROTECTED]
    );
    // …open after a good A8…
    assert_eq!(authenticate(&dev, &bus, &c, &md), RESULT_OK);
    assert_eq!(
        call(&dev, &bus, OP_ENCRYPTED_READ, &[0x8f], 42)[1],
        RESULT_OK
    );
    // …and closed again by 3C(80,00).
    write_buffer(&bus, &[0; 32]);
    assert_eq!(status(&dev, &bus, OP_COMPUTE_S, &[0x80, 0x00]), RESULT_OK);
    assert_eq!(
        call(&dev, &bus, OP_ENCRYPTED_READ, &[0x8f], 42)[..2],
        [0x01, RESULT_PROTECTED]
    );
    // Secret A never opens it.
    assert_eq!(
        call(&dev, &bus, OP_ENCRYPTED_READ, &[0x0f], 42)[..2],
        [0x01, RESULT_PROTECTED]
    );
}

#[test]
fn s7_a_power_cycle_clears_the_volatile_state_and_keeps_the_eeprom() {
    let (_, t, c) = v6_keys();
    let md = auth_pubkey_digest(&xy(&t), &ramp::<32>(0x40));
    let (dev, bus) = v6_part([9; 32]);
    assert_eq!(authenticate(&dev, &bus, &c, &md), RESULT_OK);
    assert_eq!(write_memory(&dev, &bus, 4, &[4; 32]), RESULT_OK);
    dev.reset(ResetKind::Cold);
    assert_eq!(dev.page(30), Some([0; 32]));
    assert_eq!(dev.page(31), Some([0; 32]));
    assert_eq!(dev.secret_s(), [0; 32]);
    assert!(!dev.s_from_ecdh());
    assert!(dev.buffer().is_empty());
    assert_eq!(dev.page(4), Some([4; 32]));
    assert_eq!(dev.protection(15), Some(0xc2));
    assert_eq!(dev.protection(20), Some(0x23));
}

#[test]
fn s8_set_protection_is_idempotent_one_way_and_checked() {
    let (dev, bus) = blank();
    // The host's read-then-set (§5.2).
    let set = |page: u8, flags: u8| {
        let got = call(&dev, &bus, OP_READ_PROTECTION, &[page], 2);
        assert_eq!(got[0], 0x01);
        if got[1] != flags {
            assert_eq!(
                status(&dev, &bus, OP_SET_PROTECTION, &[page, flags]),
                RESULT_OK
            );
        }
    };
    set(25, PROT_WP);
    set(25, PROT_WP);
    assert_eq!(dev.protection(25), Some(PROT_WP));
    // Setting fewer bits clears nothing.
    assert_eq!(
        status(&dev, &bus, OP_SET_PROTECTION, &[25, 0x00]),
        RESULT_OK
    );
    assert_eq!(dev.protection(25), Some(PROT_WP));
    // ECH needs ECW.
    assert_eq!(
        status(&dev, &bus, OP_SET_PROTECTION, &[15, PROT_ECH]),
        RESULT_BAD_PARAM
    );
    assert_eq!(
        status(&dev, &bus, OP_SET_PROTECTION, &[15, 0xc2]),
        RESULT_OK
    );
    // An unprotected page reads 00 (§4 notes).
    assert_eq!(
        call(&dev, &bus, OP_READ_PROTECTION, &[3], 2),
        vec![0x01, 0x00]
    );
}

// ---------------------------------------------------------------------------
// Protections (spec §5.3)
// ---------------------------------------------------------------------------

#[test]
fn plain_access_follows_the_protection_rules() {
    let (dev, bus) = provisioned(
        |_| {},
        |prot| {
            prot[0] = PROT_EPH;
            prot[25] = PROT_WP;
            prot[20] = PROT_WP | PROT_RP | PROT_AUTH;
            prot[28] = PROT_APH;
        },
    );
    assert_eq!(write_memory(&dev, &bus, 0, &[1; 32]), RESULT_PROTECTED);
    assert_eq!(write_memory(&dev, &bus, 25, &[1; 32]), RESULT_PROTECTED);
    assert_eq!(write_memory(&dev, &bus, 20, &[1; 32]), RESULT_PROTECTED);
    assert_eq!(
        call(&dev, &bus, OP_READ_MEMORY, &[20], 34)[..2],
        [0x01, RESULT_PROTECTED]
    );
    // An APH page still reads in the clear: that is the boot probe.
    let _ = read_memory(&dev, &bus, PAGE_ROM_OPTIONS);
    // Secrets and private keys never come out in the clear.
    for page in PAGE_PRIVKEY_A..=PAGE_SECRET_B {
        assert_eq!(
            call(&dev, &bus, OP_READ_MEMORY, &[page], 34)[..2],
            [0x01, RESULT_PROTECTED]
        );
    }
    // The counter takes one plain write.
    let mut counter = [0u8; 32];
    counter[0] = 0x80;
    assert_eq!(write_memory(&dev, &bus, PAGE_COUNTER, &counter), RESULT_OK);
    assert_eq!(
        write_memory(&dev, &bus, PAGE_COUNTER, &counter),
        RESULT_PROTECTED
    );
    // 30/31 always take writes.
    assert_eq!(write_memory(&dev, &bus, 30, &[3; 32]), RESULT_OK);
}

#[test]
fn opcodes_coldcard_never_sends_answer_a_failure() {
    let (dev, bus) = blank();
    let known = [
        OP_WRITE_BUFFER,
        OP_READ_MEMORY,
        OP_WRITE_MEMORY,
        OP_PAGE_AUTH,
        OP_ENCRYPTED_READ,
        OP_ENCRYPTED_WRITE,
        OP_READ_PROTECTION,
        OP_SET_PROTECTION,
        OP_GENERATE_KEY,
        OP_AUTH_PUBKEY,
        OP_COMPUTE_S,
    ];
    for op in (0..=255u8).filter(|op| !known.contains(op)).step_by(17) {
        assert_eq!(status(&dev, &bus, op, &[0]), RESULT_BAD_PARAM, "{op:#04x}");
    }
    // A frame whose length byte lies is malformed.
    assert_eq!(
        bus.start(Address::Seven(ADDRESS), Direction::Write),
        Ack::Ack
    );
    for byte in [OP_READ_MEMORY, 0x02, 0x00] {
        assert_eq!(bus.write(byte), Ack::Ack);
    }
    bus.stop();
    assert_eq!(poll(&dev, &bus, 2).0, vec![0x01, RESULT_BAD_PARAM]);
    // Only 0xFA for A8; ECDSA-mode page auth is not here.
    assert_eq!(
        status(&dev, &bus, OP_AUTH_PUBKEY, &[0xf8; 65]),
        RESULT_BAD_PARAM
    );
    write_buffer(&bus, &[0; 32]);
    assert_eq!(
        call(&dev, &bus, OP_PAGE_AUTH, &[0x80], 34)[..2],
        [0x01, RESULT_BAD_PARAM]
    );
}

// ---------------------------------------------------------------------------
// Key generation (spec §4.4)
// ---------------------------------------------------------------------------

#[test]
fn generate_key_pair_writes_a_matching_public_key_and_locks_the_private() {
    let (dev, bus) = blank();
    assert_eq!(status(&dev, &bus, OP_GENERATE_KEY, &[0x40]), RESULT_OK);
    let x = read_memory(&dev, &bus, 16);
    let y = read_memory(&dev, &bus, 17);
    let private = EcdsaPrivateKey::from_bytes(&dev.page(PAGE_PRIVKEY_A).unwrap()).unwrap();
    let mine = xy(&private);
    assert_eq!(&mine[..32], &x);
    assert_eq!(&mine[32..], &y);
    // The host's own ECDH against X‖Y (§4.4) agrees with the part's key.
    let host = EcdhPrivateKey::from_bytes(&[0x22; 32]).unwrap();
    let mut sec1 = [0u8; 65];
    sec1[0] = 4;
    sec1[1..33].copy_from_slice(&x);
    sec1[33..].copy_from_slice(&y);
    let peer = EcdsaPublicKey::from_sec1(&sec1).unwrap();
    assert!(host.diffie_hellman(&peer).is_ok());
    assert_eq!(dev.protection(PAGE_PRIVKEY_A), Some(PROT_WP));
    // The lock keeps a plain write off the private key…
    assert_eq!(
        write_memory(&dev, &bus, PAGE_PRIVKEY_A, &[1; 32]),
        RESULT_PROTECTED
    );
    // Key pairs other than A are not modelled.
    assert_eq!(
        status(&dev, &bus, OP_GENERATE_KEY, &[0x41]),
        RESULT_BAD_PARAM
    );
}

#[test]
fn provisioning_cut_off_before_the_lockdown_can_be_redone() {
    // Spec §6.2: "Everything before step 10 can be redone with new values.
    // After it, the state is permanent." Step 4 is `CB(0x40)`, lock bit set,
    // so a part that lost power after it must take a second `CB(0x40)`.
    let (dev, bus) = blank();
    assert_eq!(write_memory(&dev, &bus, 26, &[0xbb; 32]), RESULT_OK);
    assert_eq!(status(&dev, &bus, OP_GENERATE_KEY, &[0x40]), RESULT_OK);
    let first = dev.page(PAGE_PRIVKEY_A).unwrap();
    assert_eq!(write_memory(&dev, &bus, 23, &[0; 32]), RESULT_OK);
    // Power lost mid-setup; the next boot starts §6.2 again.
    dev.reset(ResetKind::Cold);
    let _ = read_memory(&dev, &bus, PAGE_ROM_OPTIONS);
    assert_eq!(write_memory(&dev, &bus, 26, &[0xbc; 32]), RESULT_OK);
    // Not the first run's key: a run that drew differently since.
    write_buffer(&bus, &[0; 32]);
    let _ = call(&dev, &bus, OP_ENCRYPTED_READ, &[0], 42);
    assert_eq!(status(&dev, &bus, OP_GENERATE_KEY, &[0x40]), RESULT_OK);
    let second = dev.page(PAGE_PRIVKEY_A).unwrap();
    assert_ne!(second, first, "a new key pair A");
    let public = xy(&EcdsaPrivateKey::from_bytes(&second).unwrap());
    assert_eq!(read_memory(&dev, &bus, 16), array32(&public[..32]));
    assert_eq!(read_memory(&dev, &bus, 17), array32(&public[32..]));

    // Step 10 sets WP on page 16; from there the key pair is permanent.
    assert_eq!(
        status(&dev, &bus, OP_SET_PROTECTION, &[PAGE_PUBKEY_A, PROT_WP]),
        RESULT_OK
    );
    assert_eq!(
        status(&dev, &bus, OP_GENERATE_KEY, &[0x40]),
        RESULT_PROTECTED
    );
    assert_eq!(dev.page(PAGE_PRIVKEY_A), Some(second));
}

// ---------------------------------------------------------------------------
// Compute S (spec §4.5, §7.3)
// ---------------------------------------------------------------------------

#[test]
fn compute_s_is_this_model_s_frozen_construction() {
    // Pinned: a change here strands every persisted device's main PIN (§7.3).
    let b = ramp::<32>(0x20);
    let page = ramp::<32>(0x60);
    assert_eq!(
        compute_s(&b, 0x9e, Some(&page), &ramp::<32>(0xa0)).to_vec(),
        hex("b7c7b550f9acc6479125a1cc86b6c7f7b0d514fd643946aef13924948e5fd0f5")
    );
    assert_eq!(
        compute_s(&b, 0x80, None, &[0; 32]).to_vec(),
        hex("14bad644ff742c19bd4e4046d2f6b133ca991d9f0c6422593d11b39ea01172df")
    );

    // On the device: S depends on secret B, page 14 and the buffer, not on
    // secret A, and the buffer survives the command.
    let run = |a: [u8; 32], b: [u8; 32]| {
        let (dev, bus) = provisioned(
            |pages| {
                pages[usize::from(PAGE_SECRET_A)] = a;
                pages[usize::from(PAGE_SECRET_B)] = b;
                pages[14] = page;
            },
            |_| {},
        );
        write_buffer(&bus, &ramp::<32>(0xa0));
        assert_eq!(status(&dev, &bus, OP_COMPUTE_S, &[0x9e, 0x00]), RESULT_OK);
        assert_eq!(dev.buffer(), ramp::<32>(0xa0).to_vec());
        dev.secret_s()
    };
    let s = run([1; 32], b);
    assert_eq!(
        s.to_vec(),
        compute_s(&b, 0x9e, Some(&page), &ramp::<32>(0xa0)).to_vec()
    );
    assert_eq!(run([2; 32], b), s, "secret A is not in it");
    assert_ne!(run([1; 32], [3; 32]), s, "secret B is");
}

#[test]
fn the_pin_stretch_loop_is_deterministic_and_takes_about_a_second() {
    // §6.4: 170 × [87(prev mac)] 3C(9E,00) A5(0x5B). Each A5's 34-byte read
    // and each 87's 34-byte write is also ~0.8 ms of bus time at 400 kHz,
    // which this transactional bus does not spend; the device's share is what
    // is measured here.
    let stretch = || {
        let (dev, bus) = provisioned(
            |pages| {
                pages[14] = [0xee; 32];
                pages[usize::from(PAGE_SECRET_B)] = [0xbb; 32];
                pages[27][..3].copy_from_slice(&[0x80, 0, 0]);
            },
            |_| {},
        );
        let start = dev.ticks();
        write_buffer(&bus, &ramp::<32>(1));
        let mut mac = Vec::new();
        for i in 0..170 {
            if i != 0 {
                write_buffer(&bus, &mac);
            }
            assert_eq!(status(&dev, &bus, OP_COMPUTE_S, &[0x9e, 0x00]), RESULT_OK);
            let frame = call(&dev, &bus, OP_PAGE_AUTH, &[0x5b], 34);
            assert_eq!(frame[1], RESULT_OK);
            mac = frame[2..].to_vec();
        }
        (mac, dev.ticks() - start)
    };
    let (first, elapsed) = stretch();
    let (second, _) = stretch();
    assert_eq!(first, second, "§6.4: the main-PIN digest must not move");
    // 4 ms of device time an iteration, so with ~1.9 ms of bus each (§3's
    // measured 5.9 ms) the whole loop lands near the real one second.
    assert_eq!(elapsed, 170 * 4_000);
}

// ---------------------------------------------------------------------------
// The flows (spec §6)
// ---------------------------------------------------------------------------

#[test]
fn factory_provisioning_then_the_boot_probe() {
    // §6.2 against a blank part, then §6.1.
    let (dev, bus) = blank();
    let rom = read_memory(&dev, &bus, PAGE_ROM_OPTIONS);
    assert_eq!(rom[1], 0x00);
    let romid: [u8; 8] = rom[ROM_ID_FIELD].try_into().unwrap();
    assert_eq!(write_memory(&dev, &bus, 26, &[0xbb; 32]), RESULT_OK);
    assert_eq!(status(&dev, &bus, OP_GENERATE_KEY, &[0x40]), RESULT_OK);
    let _ = read_memory(&dev, &bus, 16);
    let _ = read_memory(&dev, &bus, 17);
    for page in [23, 24, 18, 19] {
        assert_eq!(write_memory(&dev, &bus, page, &[0; 32]), RESULT_OK);
    }
    let a = [0x5a; 32];
    assert_eq!(write_memory(&dev, &bus, 25, &a), RESULT_OK);
    assert_eq!(write_memory(&dev, &bus, 14, &[0xee; 32]), RESULT_OK);
    for page in 0..14 {
        assert_eq!(write_memory(&dev, &bus, page, &[0; 32]), RESULT_OK);
    }
    // §5.2's sequence.
    let mut steps = vec![(25, 0x02), (26, 0x02), (16, 0x02), (18, 0x02), (14, 0x10)];
    steps.extend((0..14).map(|p| (p, 0x10)));
    steps.push((28, 0x08));
    for (page, flags) in steps {
        if call(&dev, &bus, OP_READ_PROTECTION, &[page], 2)[1] != flags {
            assert_eq!(
                status(&dev, &bus, OP_SET_PROTECTION, &[page, flags]),
                RESULT_OK
            );
        }
    }
    let mut counter = read_memory(&dev, &bus, PAGE_COUNTER);
    assert_eq!(counter[2], 0xff, "§5.1: a fresh counter reads FF FF FF");
    counter[..3].copy_from_slice(&[0x80, 0x00, 0x00]);
    assert_eq!(write_memory(&dev, &bus, PAGE_COUNTER, &counter), RESULT_OK);
    // §6.2 step 11.
    assert_eq!(write_memory(&dev, &bus, 15, &[0x77; 32]), RESULT_OK);
    assert_eq!(write_memory(&dev, &bus, 20, &[1; 32]), RESULT_OK);
    assert_eq!(write_memory(&dev, &bus, 21, &[2; 32]), RESULT_OK);
    assert_eq!(
        status(&dev, &bus, OP_SET_PROTECTION, &[15, 0xc2]),
        RESULT_OK
    );
    assert_eq!(
        status(&dev, &bus, OP_SET_PROTECTION, &[20, 0x23]),
        RESULT_OK
    );

    // A power cycle, then the boot probe: 69(28), 87, A5(0x1C), all checked
    // by the host against its own copies.
    dev.reset(ResetKind::Cold);
    let rom = read_memory(&dev, &bus, PAGE_ROM_OPTIONS);
    assert_eq!(rom[ROM_ID_FIELD], romid);
    let challenge = ramp::<32>(0x42);
    let mac = page_auth(&dev, &bus, 0x1c, &challenge);
    assert_eq!(mac, page_auth_mac(&a, &romid, &rom, &challenge, 28));

    // §6.8 gate 22/2: an encrypted write of a trick slot under secret A, then
    // the trick test's read-back.
    let old = verified_read(&dev, &bus, 5, KEY_A, &a);
    assert_eq!(old, [0; 32]);
    let slot = ramp::<32>(0xc0);
    assert_eq!(
        encrypted_write(&dev, &bus, 5, &a, &old, &slot, &ramp::<8>(1)),
        RESULT_OK
    );
    assert_eq!(verified_read(&dev, &bus, 5, KEY_A, &a), slot);
}

// ---------------------------------------------------------------------------
// Seeds, snapshots, realize
// ---------------------------------------------------------------------------

#[test]
fn the_seed_and_the_path_decide_the_rom_id_and_the_key() {
    let run = |seed: u64, path: &str| {
        let mut p = Props::new();
        p.insert("seed", Value::Uint(seed));
        let dev = Ds28c36::new(&p).unwrap();
        dev.seed_from_path(path);
        let bus = Arc::new(I2cBus::new());
        bus.attach(dev.slave()).unwrap();
        assert_eq!(status(&dev, &bus, OP_GENERATE_KEY, &[0x40]), RESULT_OK);
        (dev.rom_id(), dev.page(16).unwrap())
    };
    let first = run(1, "board/se2");
    assert_eq!(first, run(1, "board/se2"));
    let other = run(1, "board/se2b");
    assert_ne!(first.0, other.0);
    assert_ne!(first.1, other.1);
    assert_ne!(first.0, run(2, "board/se2").0);
    // A `rom-id` property wins over the minted one.
    let (dev, _) = build(&[("rom-id", Value::Uint(0x4c11_2233_4455_6677))]);
    assert_eq!(dev.rom_id(), ROMID);
}

#[test]
fn realize_mixes_the_path_in() {
    let mut p = Props::new();
    p.insert("seed", Value::Uint(1));
    let dev = Ds28c36::new(&p).unwrap();
    let hosts = HostObjects::new();
    let mut deferred = Deferred::new();
    let mut ctx = RealizeCtx::new("board/se2", RequesterId(1), &mut deferred, &hosts);
    Device::realize(&dev, &mut ctx).unwrap();
    assert_eq!(
        dev.stream_seed(),
        crate::core::rand::derive_seed(1, "board/se2")
    );
}

// ---------------------------------------------------------------------------
// Keeping the part between runs (spec §7)
// ---------------------------------------------------------------------------

/// A part behind a host medium installed as `se2`, as `--drive se2=…` does.
fn backed(medium: Arc<dyn Medium>, props: &[(&str, Value)]) -> Result<(Ds28c36, Arc<I2cBus>)> {
    let hosts = Arc::new(HostObjects::new());
    crate::dev::medium::install(&hosts, "se2", medium).expect("nothing else claimed the slot");
    let mut p = Props::new()
        .with("drive", "se2")
        .with("seed", Value::Uint(1))
        .with_hosts(hosts);
    for (name, value) in props {
        p.insert(*name, value.clone());
    }
    let dev = Ds28c36::new(&p)?;
    dev.seed_from_path("ds28c36");
    let bus = Arc::new(I2cBus::new());
    bus.attach(dev.slave()).expect("room on the bus");
    Ok((dev, bus))
}

/// What a medium holds, all of it.
fn file(medium: &Arc<dyn Medium>) -> Vec<u8> {
    let mut out = vec![0u8; medium.capacity() as usize];
    medium.read_at(0, &mut out).unwrap();
    out
}

#[test]
fn a_part_provisioned_in_one_run_passes_the_boot_probe_in_the_next() {
    // Spec §7.2 (A): a blank part the bootloader provisions. The next run's
    // boot probe (§6.1) checks the ROM ID and a MAC keyed by secret A against
    // the MCU's flash, which a run keeps, so the part has to be kept too —
    // with the main-PIN inputs of §7.1 and the protections of §5.2.
    let medium: Arc<dyn Medium> = Arc::new(RamStore::new(DRIVE_BYTES as u64));
    let (dev, bus) = backed(Arc::clone(&medium), &[]).unwrap();
    let romid = read_memory(&dev, &bus, PAGE_ROM_OPTIONS)[ROM_ID_FIELD].to_vec();
    let a = [0x5a; 32];
    assert_eq!(write_memory(&dev, &bus, PAGE_SECRET_A, &a), RESULT_OK);
    assert_eq!(
        write_memory(&dev, &bus, PAGE_SECRET_B, &[0xbb; 32]),
        RESULT_OK
    );
    assert_eq!(status(&dev, &bus, OP_GENERATE_KEY, &[0x40]), RESULT_OK);
    assert_eq!(write_memory(&dev, &bus, 14, &[0xee; 32]), RESULT_OK);
    for (page, flags) in [(25, PROT_WP), (26, PROT_WP), (14, PROT_EPH)] {
        assert_eq!(
            status(&dev, &bus, OP_SET_PROTECTION, &[page, flags]),
            RESULT_OK
        );
    }
    let mut counter = read_memory(&dev, &bus, PAGE_COUNTER);
    counter[..3].copy_from_slice(&[0x80, 0, 0]);
    assert_eq!(write_memory(&dev, &bus, PAGE_COUNTER, &counter), RESULT_OK);
    // Volatile state is not part of the drive.
    assert_eq!(write_memory(&dev, &bus, 30, &[3; 32]), RESULT_OK);
    let pin = |dev: &Ds28c36, bus: &I2cBus| {
        write_buffer(bus, &ramp::<32>(1));
        assert_eq!(status(dev, bus, OP_COMPUTE_S, &[0x9e, 0x00]), RESULT_OK);
        page_auth(dev, bus, 0x5b, &ramp::<32>(2))
    };
    let digest = pin(&dev, &bus);
    Device::flush(&dev).unwrap();
    let held = file(&medium);
    assert_eq!(held, dev.image());
    assert_eq!(&held[..COMPUTE_S_TAG.len()], COMPUTE_S_TAG);

    // The next run, another seed and path: the same part.
    let (next, bus) = backed(Arc::clone(&medium), &[("seed", Value::Uint(99))]).unwrap();
    next.seed_from_path("elsewhere");
    let rom = read_memory(&next, &bus, PAGE_ROM_OPTIONS);
    assert_eq!(rom[ROM_ID_FIELD], romid[..]);
    let challenge = ramp::<32>(0x42);
    let romid: [u8; 8] = romid.try_into().unwrap();
    assert_eq!(
        page_auth(&next, &bus, 0x1c, &challenge),
        page_auth_mac(&a, &romid, &rom, &challenge, PAGE_ROM_OPTIONS),
        "§6.1: the boot probe passes"
    );
    assert_eq!(pin(&next, &bus), digest, "§6.4: the main PIN still works");
    assert_eq!(next.protection(25), Some(PROT_WP));
    assert_eq!(next.protection(14), Some(PROT_EPH));
    assert_eq!(next.protection(PAGE_PRIVKEY_A), Some(PROT_WP));
    assert_eq!(next.page(16), dev.page(16));
    assert_eq!(next.page(30), Some([0; 32]));
    assert_eq!(
        write_memory(&next, &bus, PAGE_COUNTER, &counter),
        RESULT_PROTECTED,
        "§5.3: the counter's one write was in the last run"
    );
    // The probe's `69(28)` re-rolled the random field, which §7.1 lists as
    // state the part keeps, so the flush writes it; then a page.
    Device::flush(&next).unwrap();
    let after_probe = file(&medium);
    assert_eq!(after_probe, next.image());
    assert_eq!(
        after_probe[32 + 28 * 32..][ROM_RANDOM_FIELD],
        rom[ROM_RANDOM_FIELD]
    );
    assert_ne!(after_probe, held);
    assert_eq!(write_memory(&next, &bus, 5, &[5; 32]), RESULT_OK);
    Device::flush(&next).unwrap();
    assert_eq!(file(&medium), next.image());
    assert_eq!(&file(&medium)[32 + 5 * 32..32 + 6 * 32], &[5; 32]);
}

#[test]
fn a_drive_that_is_not_this_model_s_part_is_refused() {
    // Wrong size.
    let short: Arc<dyn Medium> = Arc::new(RamStore::new(DRIVE_BYTES as u64 - 1));
    assert!(backed(short, &[]).is_err());
    // Another Compute S construction (spec §7.2 (B), §7.3 point 4): loading
    // it would hand the host a different main-PIN digest.
    let (dev, _) = blank();
    let mut image = dev.image();
    image[COMPUTE_S_TAG.len() - 1] ^= 1;
    assert!(backed(crate::dev::medium::from_bytes(&image), &[]).is_err());
    // A counter flag that is neither 0 nor 1.
    let mut image = dev.image();
    *image.last_mut().unwrap() = 2;
    assert!(backed(crate::dev::medium::from_bytes(&image), &[]).is_err());
    // A part a read-only medium holds loads; changing it then fails the flush.
    let image = dev.image();
    let ro = Arc::new(ReadOnly(crate::dev::medium::from_bytes(&image)));
    let (dev, bus) = backed(ro, &[]).unwrap();
    Device::flush(&dev).unwrap();
    assert_eq!(write_memory(&dev, &bus, 5, &[5; 32]), RESULT_OK);
    assert!(Device::flush(&dev).is_err());
}

/// A medium that refuses writes, as a file opened `,ro` does.
#[derive(Debug)]
struct ReadOnly(Arc<dyn Medium>);

impl Medium for ReadOnly {
    fn capacity(&self) -> u64 {
        self.0.capacity()
    }
    fn read_at(&self, offset: u64, dst: &mut [u8]) -> crate::core::space::MemResult {
        self.0.read_at(offset, dst)
    }
    fn write_at(&self, _offset: u64, _src: &[u8]) -> crate::core::space::MemResult {
        Err(crate::core::error::BusError::Protected)
    }
    fn is_read_only(&self) -> bool {
        true
    }
}

/// One device's chunk, on its own.
fn save(dev: &Ds28c36) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("se2", DS28C36_CLASS.name).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w
            .chunk("se2", DS28C36_CLASS.name, DS28C36_CLASS.version)
            .unwrap();
        dev.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

fn load(dev: &Ds28c36, bytes: &[u8]) -> Result<()> {
    let reader = StateReader::new(bytes).unwrap();
    let chunk = reader
        .load(
            "se2",
            DS28C36_CLASS.name,
            DS28C36_CLASS.version,
            &Migrations::new(),
        )
        .unwrap();
    dev.load(&mut chunk.reader())
}

#[test]
fn a_part_mid_session_round_trips_to_an_identical_chunk() {
    let (_, t, c) = v6_keys();
    let md = auth_pubkey_digest(&xy(&t), &ramp::<32>(0x40));
    let (dev, bus) = v6_part([9; 32]);
    // Something in every corner: an ECDH-derived S, a buffer, pages 30/31, a
    // stream position, and a command still busy with its answer unread.
    assert_eq!(authenticate(&dev, &bus, &c, &md), RESULT_OK);
    let _ = read_memory(&dev, &bus, PAGE_ROM_OPTIONS);
    write_buffer(&bus, &ramp::<32>(3));
    send(&bus, OP_PAGE_AUTH, &[0x4f]);
    assert!(dev.busy());

    let bytes = save(&dev);
    let (other, bus2) = blank();
    load(&other, &bytes).unwrap();
    assert_eq!(save(&other), bytes, "identical state, identical chunk");
    // And the restored part finishes what the first was doing.
    other.advance_to(other.ticks() + BusyTimes::HMAC);
    dev.advance_to(dev.ticks() + BusyTimes::HMAC);
    assert_eq!(try_read(&bus2, 34), try_read(&bus, 34));
    assert_eq!(
        call(&other, &bus2, OP_ENCRYPTED_READ, &[0x8f], 42)[2..10],
        call(&dev, &bus, OP_ENCRYPTED_READ, &[0x8f], 42)[2..10],
        "the stream resumed where it was"
    );
}

#[test]
fn a_snapshot_under_another_compute_s_tag_is_refused() {
    let (dev, _) = blank();
    let mut bytes = save(&dev);
    // The tag is the first thing in the chunk; flip its last byte wherever it
    // landed in the file.
    let at = bytes
        .windows(COMPUTE_S_TAG.len())
        .position(|w| w == COMPUTE_S_TAG)
        .unwrap();
    bytes[at + COMPUTE_S_TAG.len() - 1] ^= 1;
    let (other, _) = blank();
    assert!(load(&other, &bytes).is_err());
}

#[test]
fn a_debug_peek_moves_nothing() {
    let (dev, bus) = provisioned(|_| {}, |_| {});
    send(&bus, OP_READ_MEMORY, &[0]);
    dev.advance_to(dev.ticks() + BusyTimes::READ);
    let slave = dev.slave();
    assert_eq!(slave.peek(), 0x21);
    assert_eq!(slave.peek(), 0x21);
    assert_eq!(try_read(&bus, 2), Some(vec![0x21, RESULT_OK]));
}
